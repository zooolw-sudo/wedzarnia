package pl.zooolw.wedzarnia;

import android.app.Notification;
import android.app.NotificationChannel;
import android.app.NotificationManager;
import android.app.PendingIntent;
import android.app.Service;
import android.content.Context;
import android.content.Intent;
import android.content.pm.ServiceInfo;
import android.os.Build;
import android.os.IBinder;
import android.os.PowerManager;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.InputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.util.Locale;

/**
 * Powiadomienia w tle: w trakcie wędzenia co 10 s pyta sterownik o stan, pokazuje stałe powiadomienie
 * z temperaturą komory i wysyła alarmy (sonda blisko celu, etap, potwierdzenie, sonda wypadła, komora
 * odbiega, koniec, awaria, brak połączenia) – także przy wygaszonym ekranie i zamkniętej aplikacji.
 * Działa tylko w sieci domowej (bez internetu). Gdy aplikacja jest na ekranie, alarmy pokazuje ona sama.
 */
public class MonitorService extends Service {
    static final String CH_ALARM = "alarmy", CH_STATE = "stan";
    static final int ID_STATE = 1;
    static volatile boolean appVisible = false;

    private volatile boolean running = false;
    private Thread worker;
    private String host = "";
    private String[] names = {"Sonda 1", "Sonda 2", "Sonda 3", "Sonda 4"};
    private JSONObject al = new JSONObject();
    private long lastEv = -1, lastOk = 0;
    private boolean connWarned = false, finalShown = false;
    private int nextId = 100;

    /** Wołane przez aplikację: pusty tekst = koniec monitorowania. */
    static void control(Context c, String json) {
        try {
            Intent i = new Intent(c, MonitorService.class);
            if (json == null || json.isEmpty()) { c.stopService(i); return; }
            i.putExtra("cfg", json);
            if (Build.VERSION.SDK_INT >= 26) c.startForegroundService(i); else c.startService(i);
        } catch (Exception ignored) {
            // np. Android 12+ nie pozwala uruchomić usługi w tle – aplikacja spróbuje ponownie, gdy będzie na ekranie
        }
    }

    @Override public IBinder onBind(Intent intent) { return null; }

    @Override
    public int onStartCommand(Intent intent, int flags, int startId) {
        channels();
        Notification n = stateNotif("Wędzarnia", "Łączę ze sterownikiem…");
        try {
            if (Build.VERSION.SDK_INT >= 29) startForeground(ID_STATE, n, ServiceInfo.FOREGROUND_SERVICE_TYPE_DATA_SYNC);
            else startForeground(ID_STATE, n);
        } catch (Exception e) { stopSelf(); return START_NOT_STICKY; }
        if (intent != null && intent.hasExtra("cfg")) {
            try {
                JSONObject c = new JSONObject(intent.getStringExtra("cfg"));
                host = c.optString("host", host);
                JSONArray nm = c.optJSONArray("names");
                if (nm != null) for (int i = 0; i < 4 && i < nm.length(); i++) names[i] = nm.optString(i, names[i]);
                if (c.has("al")) al = c.getJSONObject("al");
                if (lastEv < 0) lastEv = c.optLong("ev", -1);
            } catch (Exception ignored) { }
        }
        if (!running) {
            running = true;
            finalShown = false;
            lastOk = System.currentTimeMillis();
            worker = new Thread(this::loop, "wedzarnia-monitor");
            worker.start();
        }
        return START_REDELIVER_INTENT;
    }

    @Override
    public void onDestroy() {
        running = false;
        if (worker != null) worker.interrupt();
        super.onDestroy();
    }

    private void loop() {
        while (running) {
            try {
                JSONObject d = fetch("http://" + host + "/api/state");
                lastOk = System.currentTimeMillis();
                if (connWarned) { connWarned = false; cancel(9); }
                handle(d);
            } catch (Exception e) {
                if (!connWarned && on("conn") && System.currentTimeMillis() - lastOk > 120000) {
                    connWarned = true;
                    alarm(9, "Brak połączenia ze sterownikiem", "Od 2 minut sterownik nie odpowiada. Wędzenie trwa dalej w sterowniku – sprawdź WiFi.", true);
                }
            }
            try { Thread.sleep(10000); } catch (InterruptedException ie) { break; }
        }
    }

    private boolean on(String k) { return al.optInt(k, 1) != 0; }

    private void handle(JSONObject d) throws Exception {
        String st = d.optString("st");
        JSONObject k = d.getJSONObject("k");
        JSONArray p = d.getJSONArray("p");
        // stałe powiadomienie z temperaturami
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < 4; i++) {
            JSONObject pi = p.getJSONObject(i);
            if (pi.optInt("err", 1) != 0) continue;
            if (sb.length() > 0) sb.append(" · ");
            sb.append(names[i]).append(' ').append(fmt(pi.optDouble("t"))).append("°");
        }
        String title = "Komora " + (k.optInt("err", 1) == 0 ? fmt(k.optDouble("t")) + " °C" : "– brak odczytu") + " (zadana " + Math.round(k.optDouble("set")) + " °C)";
        JSONObject pg = d.optJSONObject("prog");
        if (pg != null) {
            JSONArray sts = pg.optJSONArray("st");
            int i = pg.optInt("i");
            String nm = sts != null && i < sts.length() ? sts.getJSONObject(i).optString("nm") : "";
            sb.insert(0, "Etap " + (i + 1) + "/" + pg.optInt("n") + " " + nm + (pg.optInt("wait") == 1 ? " – czeka na potwierdzenie" : "") + "\n");
        }
        notify(ID_STATE, stateNotif(title, sb.toString()));
        // nowe zdarzenia
        long ev = d.optLong("ev");
        JSONArray evs = d.optJSONArray("evs");
        if (lastEv < 0) lastEv = ev;
        if (evs != null) {
            for (int j = 0; j < evs.length(); j++) {
                JSONObject e = evs.getJSONObject(j);
                long n = e.optLong("n");
                if (n <= lastEv) continue;
                String ty = e.optString("ty"), tx = names(e.optString("tx"));
                boolean show;
                String t;
                boolean loud;
                switch (ty) {
                    case "near": show = on("near"); t = "Sonda blisko celu"; loud = false; break;
                    case "probe": show = true; t = "Cel osiągnięty"; loud = false; break;
                    case "stage": show = on("stage"); t = "Nowy etap"; loud = false; break;
                    case "wait": show = on("wait"); t = "Potwierdź przejście"; loud = true; break;
                    case "drop": show = on("drop"); t = "Sprawdź sondę"; loud = true; break;
                    case "dev": show = on("dev"); t = "Komora odbiega od zadanej"; loud = true; break;
                    case "done": show = true; t = "Wędzenie zakończone"; loud = true; break;
                    case "fault": show = true; t = "Awaria – grzałka wyłączona"; loud = true; break;
                    case "tune": show = st.equals("done") || st.equals("fault"); t = "Strojenie PID"; loud = true; break;
                    case "bat": show = true; t = "Akumulator"; loud = false; break;
                    default: show = false; t = ""; loud = false;
                }
                if (show && !appVisible) alarm(nextId++, t, tx, loud);
                if (ty.equals("done") || ty.equals("fault")) finalShown = true;
            }
        }
        lastEv = ev;
        if (!st.equals("run")) {   // proces zakończony: powiadomienie końcowe zostaje, usługa kończy pracę
            running = false;
            stopForeground(true);
            stopSelf();
        }
    }

    private String names(String tx) {
        for (int i = 0; i < 4; i++) tx = tx.replace("Sonda S" + (i + 1), names[i]);
        return tx;
    }

    private static String fmt(double v) {
        return Double.isNaN(v) ? "--" : String.format(Locale.US, "%.1f", v).replace('.', ',');
    }

    private JSONObject fetch(String u) throws Exception {
        HttpURLConnection c = (HttpURLConnection) new URL(u).openConnection();
        c.setConnectTimeout(4000);
        c.setReadTimeout(5000);
        try (InputStream in = c.getInputStream()) {
            ByteArrayOutputStream out = new ByteArrayOutputStream();
            byte[] b = new byte[4096];
            int n;
            while ((n = in.read(b)) > 0) out.write(b, 0, n);
            return new JSONObject(out.toString("UTF-8"));
        } finally {
            c.disconnect();
        }
    }

    // ---------- powiadomienia ----------
    private void channels() {
        if (Build.VERSION.SDK_INT < 26) return;
        NotificationManager nm = getSystemService(NotificationManager.class);
        NotificationChannel a = new NotificationChannel(CH_ALARM, "Alarmy wędzarni", NotificationManager.IMPORTANCE_HIGH);
        a.setDescription("Koniec wędzenia, awaria, etapy, sonda blisko celu");
        a.enableVibration(true);
        nm.createNotificationChannel(a);
        NotificationChannel s = new NotificationChannel(CH_STATE, "Stan wędzenia", NotificationManager.IMPORTANCE_LOW);
        s.setDescription("Stałe powiadomienie z temperaturą komory w trakcie wędzenia");
        nm.createNotificationChannel(s);
    }

    private PendingIntent openApp() {
        Intent i = new Intent(this, MainActivity.class).addFlags(Intent.FLAG_ACTIVITY_SINGLE_TOP | Intent.FLAG_ACTIVITY_NEW_TASK);
        return PendingIntent.getActivity(this, 0, i, Build.VERSION.SDK_INT >= 23 ? PendingIntent.FLAG_IMMUTABLE | PendingIntent.FLAG_UPDATE_CURRENT : PendingIntent.FLAG_UPDATE_CURRENT);
    }

    @SuppressWarnings("deprecation")
    private Notification.Builder builder(String ch) {
        return Build.VERSION.SDK_INT >= 26 ? new Notification.Builder(this, ch) : new Notification.Builder(this);
    }

    private Notification stateNotif(String title, String text) {
        Notification.Builder b = builder(CH_STATE)
                .setSmallIcon(R.drawable.ic_stat)
                .setContentTitle(title)
                .setContentText(text.replace('\n', ' '))
                .setStyle(new Notification.BigTextStyle().bigText(text))
                .setOngoing(true)
                .setOnlyAlertOnce(true)
                .setContentIntent(openApp());
        return b.build();
    }

    @SuppressWarnings("deprecation")
    private void alarm(int id, String title, String text, boolean loud) {
        Notification.Builder b = builder(CH_ALARM)
                .setSmallIcon(R.drawable.ic_stat)
                .setContentTitle(title)
                .setContentText(text)
                .setStyle(new Notification.BigTextStyle().bigText(text))
                .setAutoCancel(true)
                .setContentIntent(openApp())
                .setCategory(Notification.CATEGORY_ALARM);
        if (Build.VERSION.SDK_INT < 26) b.setPriority(Notification.PRIORITY_HIGH).setDefaults(Notification.DEFAULT_ALL);
        notify(id, b.build());
        if (loud) wakeScreen();
    }

    @SuppressWarnings("deprecation")
    private void wakeScreen() {
        try {
            PowerManager pm = (PowerManager) getSystemService(Context.POWER_SERVICE);
            PowerManager.WakeLock wl = pm.newWakeLock(PowerManager.SCREEN_BRIGHT_WAKE_LOCK | PowerManager.ACQUIRE_CAUSES_WAKEUP, "wedzarnia:alarm");
            wl.acquire(10000);
        } catch (Exception ignored) { }
    }

    private void notify(int id, Notification n) {
        try { ((NotificationManager) getSystemService(Context.NOTIFICATION_SERVICE)).notify(id, n); } catch (Exception ignored) { }
    }

    private void cancel(int id) {
        try { ((NotificationManager) getSystemService(Context.NOTIFICATION_SERVICE)).cancel(id); } catch (Exception ignored) { }
    }
}
