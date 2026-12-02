package pl.zooolw.wedzarnia;

import android.annotation.SuppressLint;
import android.app.Activity;
import android.app.AlertDialog;
import android.content.ClipData;
import android.content.ClipboardManager;
import android.content.Context;
import android.content.Intent;
import android.content.pm.ActivityInfo;
import android.content.res.Configuration;
import android.net.Uri;
import android.net.nsd.NsdManager;
import android.net.nsd.NsdServiceInfo;
import android.net.wifi.WifiManager;
import android.os.Build;
import android.os.Bundle;
import android.os.PowerManager;
import android.print.PrintAttributes;
import android.print.PrintManager;
import android.content.pm.PackageManager;
import android.view.Gravity;
import android.view.View;
import android.view.Window;
import android.view.WindowInsets;
import android.view.WindowInsetsController;
import android.view.WindowManager;
import android.webkit.JavascriptInterface;
import android.webkit.ValueCallback;
import android.webkit.WebChromeClient;
import android.webkit.WebSettings;
import android.webkit.WebView;
import android.webkit.WebViewClient;
import android.widget.TextView;

import java.io.File;
import java.io.FileOutputStream;
import java.io.PrintWriter;
import java.io.StringWriter;
import java.net.InetAddress;

/**
 * Ekran aplikacji Wędzarnia: interfejs z assets (index.html) w WebView.
 * Dane i sterowanie idą bezpośrednio do ESP32 w sieci lokalnej (HTTP).
 * Aplikacja dodaje to, czego sama strona nie umie: wyszukanie ESP32 w sieci (mDNS/NSD),
 * tryb wyświetlacza ściennego (poziomo, pełny ekran, ekran nie gaśnie) i dźwięk bez dotknięcia.
 */
public class MainActivity extends Activity {

    private WebView web;
    private static final int REQ_FILE = 41;
    private ValueCallback<Uri[]> fileCallback;   // wybór pliku .bin do aktualizacji sterownika
    private volatile boolean fullscreen = true;
    private volatile boolean keepOn = true;
    private volatile boolean board = false;   // tryb tablicy: ekran nie gaśnie (bez zmiany ustawienia)

    private NsdManager nsd;
    private NsdManager.DiscoveryListener discovery;
    private WifiManager.MulticastLock multicastLock;
    private volatile boolean resolving = false;
    private volatile String foundHost = "";

    @SuppressLint({"SetJavaScriptEnabled", "AddJavascriptInterface"})
    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        installCrashLog();
        final String lastCrash = getSharedPreferences("crash", MODE_PRIVATE).getString("text", null);
        if (lastCrash != null) {
            // po awarii startujemy bez pełnego ekranu, żeby nic nie przeszkodziło w uruchomieniu
            getSharedPreferences("crash", MODE_PRIVATE).edit().remove("text").commit();
            getSharedPreferences("ui", MODE_PRIVATE).edit().putBoolean("fullscreen", false).commit();
        }
        try {
            getWindow().setStatusBarColor(0xFF151C2B);
            getWindow().setNavigationBarColor(0xFF0D121B);
        } catch (Exception ignored) { }
        fullscreen = getSharedPreferences("ui", MODE_PRIVATE).getBoolean("fullscreen", true);
        keepOn = getSharedPreferences("ui", MODE_PRIVATE).getBoolean("keepOn", true);
        foundHost = getSharedPreferences("ui", MODE_PRIVATE).getString("foundHost", "");
        // tablet (najmniejszy bok co najmniej 600 dp) trzymamy poziomo; telefon obraca się swobodnie
        try {
            if (getResources().getConfiguration().smallestScreenWidthDp >= 600) {
                setRequestedOrientation(ActivityInfo.SCREEN_ORIENTATION_SENSOR_LANDSCAPE);
            }
        } catch (Exception ignored) { }

        try {
            web = new WebView(this);
        } catch (Throwable e) {
            // brak albo wyłączony składnik Android System WebView
            showMessage("Nie można uruchomić ekranu aplikacji.\n\nZaktualizuj albo włącz „Android System WebView” i „Chrome” w Sklepie Play, potem otwórz Wędzarnię ponownie.\n\n" + e);
            return;
        }
        web.setBackgroundColor(0xFF0D121B);
        WebSettings s = web.getSettings();
        s.setJavaScriptEnabled(true);
        s.setDomStorageEnabled(true);
        s.setAllowFileAccess(true);
        // strona z assets odpytuje ESP32 po HTTP w sieci lokalnej
        s.setAllowUniversalAccessFromFileURLs(true);
        // alarm końca wędzenia ma zabrzmieć bez dotykania ekranu
        s.setMediaPlaybackRequiresUserGesture(false);
        s.setLoadsImagesAutomatically(true);
        web.addJavascriptInterface(new Bridge(), "AndroidWedzarnia");
        web.setWebViewClient(new WebViewClient() {
            @SuppressWarnings("deprecation")
            @Override
            public boolean shouldOverrideUrlLoading(WebView view, String url) {
                if (url.startsWith("file:")) return false;
                try { startActivity(new Intent(Intent.ACTION_VIEW, Uri.parse(url))); } catch (Exception ignored) { }
                return true;
            }
        });
        web.setWebChromeClient(new WebChromeClient() {
            @Override
            public boolean onShowFileChooser(WebView view, ValueCallback<Uri[]> cb, FileChooserParams params) {
                if (fileCallback != null) fileCallback.onReceiveValue(null);
                fileCallback = cb;
                Intent i = new Intent(Intent.ACTION_GET_CONTENT);
                i.addCategory(Intent.CATEGORY_OPENABLE);
                i.setType("*/*");   // plik .bin nie ma własnego typu – pokazujemy wszystkie
                try {
                    startActivityForResult(Intent.createChooser(i, "Wybierz plik programu (.bin)"), REQ_FILE);
                } catch (Exception e) {
                    fileCallback = null;
                    cb.onReceiveValue(null);
                    return false;
                }
                return true;
            }
        });
        setContentView(web);
        // pełny ekran i podświetlenie dopiero po utworzeniu okna (Android 11+ wymaga gotowego widoku)
        applyFullscreen();
        applyKeepOn();
        web.loadUrl("file:///android_asset/index.html");
        if (lastCrash != null) showCrash(lastCrash);
    }

    // ---------- zapis awarii: przy następnym uruchomieniu aplikacja pokaże, co się stało ----------

    private void installCrashLog() {
        final Thread.UncaughtExceptionHandler prev = Thread.getDefaultUncaughtExceptionHandler();
        if (prev instanceof CrashLog) return;
        Thread.setDefaultUncaughtExceptionHandler(new CrashLog(prev));
    }

    private class CrashLog implements Thread.UncaughtExceptionHandler {
        private final Thread.UncaughtExceptionHandler prev;
        CrashLog(Thread.UncaughtExceptionHandler prev) { this.prev = prev; }

        @Override
        public void uncaughtException(Thread th, Throwable e) {
            try {
                StringWriter sw = new StringWriter();
                e.printStackTrace(new PrintWriter(sw));
                String ver = "";
                try { ver = getPackageManager().getPackageInfo(getPackageName(), 0).versionName; } catch (Exception ignored) { }
                String text = "Wędzarnia " + ver + " · " + Build.MANUFACTURER + " " + Build.MODEL
                        + " · Android " + Build.VERSION.RELEASE + " (API " + Build.VERSION.SDK_INT + ")\n\n" + sw;
                if (text.length() > 6000) text = text.substring(0, 6000);
                getSharedPreferences("crash", MODE_PRIVATE).edit().putString("text", text).commit();
            } catch (Throwable ignored) { }
            if (prev != null) prev.uncaughtException(th, e);
        }
    }

    private void showCrash(final String text) {
        try {
            new AlertDialog.Builder(this)
                    .setTitle("Aplikacja się wcześniej zamknęła")
                    .setMessage("Zrób zrzut ekranu albo skopiuj ten opis i wyślij go Claude'owi.\n\n" + text)
                    .setPositiveButton("Kopiuj", (d, w) -> {
                        try {
                            ClipboardManager cm = (ClipboardManager) getSystemService(Context.CLIPBOARD_SERVICE);
                            cm.setPrimaryClip(ClipData.newPlainText("Wędzarnia – błąd", text));
                        } catch (Exception ignored) { }
                    })
                    .setNegativeButton("Zamknij", null)
                    .show();
        } catch (Exception ignored) { }
    }

    private void showMessage(String text) {
        TextView tv = new TextView(this);
        tv.setText(text);
        tv.setTextColor(0xFFE7EBF2);
        tv.setBackgroundColor(0xFF0D121B);
        tv.setTextSize(18);
        tv.setGravity(Gravity.CENTER);
        int p = (int) (24 * getResources().getDisplayMetrics().density);
        tv.setPadding(p, p, p, p);
        setContentView(tv);
    }

    /** Most między stroną a aplikacją. */
    private class Bridge {
        @JavascriptInterface
        public boolean isNight() { return isNightMode(); }

        @JavascriptInterface
        public String getFoundHost() { return foundHost; }

        @JavascriptInterface
        public void discover() {
            runOnUiThread(new Runnable() {
                @Override
                public void run() { startDiscovery(); }
            });
        }

        @JavascriptInterface
        public boolean getFullscreen() { return fullscreen; }

        @JavascriptInterface
        public void setFullscreen(final boolean on) {
            fullscreen = on;
            getSharedPreferences("ui", MODE_PRIVATE).edit().putBoolean("fullscreen", on).apply();
            runOnUiThread(new Runnable() {
                @Override
                public void run() { applyFullscreen(); }
            });
        }

        /** Powiadomienia w tle: JSON z adresem i ustawieniami alarmów, pusty = wyłącz. */
        @JavascriptInterface
        public void monitor(final String json) {
            if (json != null && !json.isEmpty() && Build.VERSION.SDK_INT >= 33
                    && checkSelfPermission("android.permission.POST_NOTIFICATIONS") != PackageManager.PERMISSION_GRANTED) {
                runOnUiThread(() -> { try { requestPermissions(new String[]{"android.permission.POST_NOTIFICATIONS"}, 42); } catch (Exception ignored) { } });
            }
            MonitorService.control(MainActivity.this, json);
        }

        @JavascriptInterface
        public void boardMode(final boolean on) {
            board = on;
            runOnUiThread(() -> applyKeepOn());
        }

        /** Jasność ekranu 0–1, wartość ujemna = jasność systemowa. */
        @JavascriptInterface
        public void setBrightness(final float v) {
            runOnUiThread(() -> {
                try {
                    WindowManager.LayoutParams lp = getWindow().getAttributes();
                    lp.screenBrightness = v < 0 ? WindowManager.LayoutParams.BRIGHTNESS_OVERRIDE_NONE : Math.max(0.01f, Math.min(1f, v));
                    getWindow().setAttributes(lp);
                } catch (Exception ignored) { }
            });
        }

        /** Alarm: wybudza ekran na chwilę. */
        @JavascriptInterface
        @SuppressWarnings("deprecation")
        public void wake() {
            try {
                PowerManager pm = (PowerManager) getSystemService(Context.POWER_SERVICE);
                pm.newWakeLock(PowerManager.SCREEN_BRIGHT_WAKE_LOCK | PowerManager.ACQUIRE_CAUSES_WAKEUP, "wedzarnia:alarm").acquire(10000);
            } catch (Exception ignored) { }
        }

        /** Raport partii do PDF (systemowe „Zapisz jako PDF” albo drukarka). */
        @JavascriptInterface
        public void printPage(final String title) {
            runOnUiThread(() -> {
                try {
                    PrintManager pm = (PrintManager) getSystemService(Context.PRINT_SERVICE);
                    pm.print(title, web.createPrintDocumentAdapter(title), new PrintAttributes.Builder().setMediaSize(PrintAttributes.MediaSize.ISO_A4).build());
                } catch (Exception ignored) { }
            });
        }

        /** Udostępnij plik tekstowy (CSV, JSON) – Dysk, poczta, komunikator. */
        @JavascriptInterface
        public void shareText(final String name, final String mime, final String text) {
            runOnUiThread(() -> {
                try {
                    String safe = name.replaceAll("[^A-Za-z0-9._-]", "_");
                    File f = new File(ShareProvider.dir(MainActivity.this), safe);
                    try (FileOutputStream o = new FileOutputStream(f)) { o.write(text.getBytes("UTF-8")); }
                    Uri uri = Uri.parse("content://" + ShareProvider.AUTH + "/" + safe);
                    Intent i = new Intent(Intent.ACTION_SEND).setType(mime).putExtra(Intent.EXTRA_STREAM, uri)
                            .putExtra(Intent.EXTRA_SUBJECT, safe).addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION);
                    i.setClipData(ClipData.newRawUri(safe, uri));
                    startActivity(Intent.createChooser(i, safe));
                } catch (Exception ignored) { }
            });
        }

        @JavascriptInterface
        public boolean getKeepOn() { return keepOn; }

        @JavascriptInterface
        public void setKeepOn(final boolean on) {
            keepOn = on;
            getSharedPreferences("ui", MODE_PRIVATE).edit().putBoolean("keepOn", on).apply();
            runOnUiThread(new Runnable() {
                @Override
                public void run() { applyKeepOn(); }
            });
        }
    }

    // ---------- wyszukiwanie ESP32 w sieci (usługa _http._tcp o nazwie „wedzarnia”) ----------

    private void startDiscovery() {
        stopDiscovery();
        try {
            WifiManager wm = (WifiManager) getApplicationContext().getSystemService(Context.WIFI_SERVICE);
            if (wm != null) {
                multicastLock = wm.createMulticastLock("wedzarnia");
                multicastLock.setReferenceCounted(false);
                multicastLock.acquire();
            }
        } catch (Exception ignored) { }
        try {
            nsd = (NsdManager) getSystemService(Context.NSD_SERVICE);
            discovery = new NsdManager.DiscoveryListener() {
                @Override public void onStartDiscoveryFailed(String type, int code) { }
                @Override public void onStopDiscoveryFailed(String type, int code) { }
                @Override public void onDiscoveryStarted(String type) { }
                @Override public void onDiscoveryStopped(String type) { }
                @Override public void onServiceLost(NsdServiceInfo info) { }
                @Override
                public void onServiceFound(NsdServiceInfo info) {
                    String name = info.getServiceName();
                    if (name != null && name.toLowerCase().startsWith("wedzarnia")) resolve(info);
                }
            };
            nsd.discoverServices("_http._tcp.", NsdManager.PROTOCOL_DNS_SD, discovery);
        } catch (Exception e) {
            discovery = null;
        }
    }

    @SuppressWarnings("deprecation")
    private void resolve(NsdServiceInfo info) {
        if (resolving || nsd == null) return;
        resolving = true;
        try {
            nsd.resolveService(info, new NsdManager.ResolveListener() {
                @Override
                public void onResolveFailed(NsdServiceInfo i, int code) { resolving = false; }

                @Override
                public void onServiceResolved(NsdServiceInfo i) {
                    resolving = false;
                    InetAddress h = i.getHost();
                    if (h == null) return;
                    String ip = h.getHostAddress();
                    if (ip == null || ip.contains(":")) return;   // tylko IPv4
                    final String host = i.getPort() == 80 || i.getPort() <= 0 ? ip : ip + ":" + i.getPort();
                    foundHost = host;
                    getSharedPreferences("ui", MODE_PRIVATE).edit().putString("foundHost", host).apply();
                    runOnUiThread(new Runnable() {
                        @Override
                        public void run() {
                            if (web != null) web.evaluateJavascript("window.__found&&window.__found('" + host + "')", null);
                        }
                    });
                }
            });
        } catch (Exception e) {
            resolving = false;
        }
    }

    private void stopDiscovery() {
        try { if (nsd != null && discovery != null) nsd.stopServiceDiscovery(discovery); } catch (Exception ignored) { }
        discovery = null;
        resolving = false;
        try { if (multicastLock != null && multicastLock.isHeld()) multicastLock.release(); } catch (Exception ignored) { }
        multicastLock = null;
    }

    // ---------- ekran ----------

    private boolean isNightMode() {
        return (getResources().getConfiguration().uiMode & Configuration.UI_MODE_NIGHT_MASK) == Configuration.UI_MODE_NIGHT_YES;
    }

    @Override
    public void onConfigurationChanged(Configuration newConfig) {
        super.onConfigurationChanged(newConfig);
        if (web != null) web.evaluateJavascript("window.__nightMode&&window.__nightMode()", null);
    }

    @Override
    protected void onResume() {
        super.onResume();
        MonitorService.appVisible = true;
        startDiscovery();
        if (web != null) {
            web.onResume();
            web.evaluateJavascript("window.__nightMode&&window.__nightMode()", null);
        }
    }

    @Override
    protected void onPause() {
        // WebView działa dalej (odpytuje ESP32 i może dać alarm), zatrzymujemy tylko wyszukiwanie
        stopDiscovery();
        MonitorService.appVisible = false;
        super.onPause();
    }

    @Override
    public void onWindowFocusChanged(boolean hasFocus) {
        if (web == null) { super.onWindowFocusChanged(hasFocus); return; }
        super.onWindowFocusChanged(hasFocus);
        if (hasFocus) applyFullscreen();
    }

    private void applyKeepOn() {
        try {
            if (keepOn || board) getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
            else getWindow().clearFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        } catch (Exception ignored) { }
    }

    private void applyFullscreen() {
        try {
            applyFullscreenUnsafe();
        } catch (Exception ignored) {
            // pełny ekran to tylko wygoda: jeśli system go odrzuci, aplikacja działa dalej z paskami
        }
    }

    @SuppressWarnings("deprecation")
    private void applyFullscreenUnsafe() {
        Window w = getWindow();
        View decor = w.getDecorView();   // tworzy okno, zanim zapytamy o kontroler pasków
        boolean on = fullscreen;
        if (on) w.addFlags(WindowManager.LayoutParams.FLAG_FULLSCREEN);
        else w.clearFlags(WindowManager.LayoutParams.FLAG_FULLSCREEN);
        if (Build.VERSION.SDK_INT >= 28) {
            WindowManager.LayoutParams lp = w.getAttributes();
            lp.layoutInDisplayCutoutMode = on
                    ? WindowManager.LayoutParams.LAYOUT_IN_DISPLAY_CUTOUT_MODE_SHORT_EDGES
                    : WindowManager.LayoutParams.LAYOUT_IN_DISPLAY_CUTOUT_MODE_DEFAULT;
            w.setAttributes(lp);
        }
        if (Build.VERSION.SDK_INT >= 30) {
            w.setDecorFitsSystemWindows(!on);
            WindowInsetsController c = decor.getWindowInsetsController();
            if (c == null) c = w.getInsetsController();
            if (c != null) {
                if (on) {
                    c.setSystemBarsBehavior(WindowInsetsController.BEHAVIOR_SHOW_TRANSIENT_BARS_BY_SWIPE);
                    c.hide(WindowInsets.Type.systemBars());
                } else {
                    c.show(WindowInsets.Type.systemBars());
                }
            }
        } else {
            decor.setSystemUiVisibility(on
                    ? View.SYSTEM_UI_FLAG_IMMERSIVE_STICKY
                      | View.SYSTEM_UI_FLAG_FULLSCREEN
                      | View.SYSTEM_UI_FLAG_HIDE_NAVIGATION
                      | View.SYSTEM_UI_FLAG_LAYOUT_STABLE
                      | View.SYSTEM_UI_FLAG_LAYOUT_FULLSCREEN
                      | View.SYSTEM_UI_FLAG_LAYOUT_HIDE_NAVIGATION
                    : View.SYSTEM_UI_FLAG_VISIBLE);
        }
    }

    @Override
    protected void onDestroy() {
        stopDiscovery();
        if (web != null) {
            web.destroy();
            web = null;
        }
        super.onDestroy();
    }

    @Override
    protected void onActivityResult(int requestCode, int resultCode, Intent data) {
        super.onActivityResult(requestCode, resultCode, data);
        if (requestCode != REQ_FILE || fileCallback == null) return;
        Uri[] res = null;
        if (resultCode == RESULT_OK && data != null && data.getData() != null) res = new Uri[]{data.getData()};
        fileCallback.onReceiveValue(res);
        fileCallback = null;
    }
}
