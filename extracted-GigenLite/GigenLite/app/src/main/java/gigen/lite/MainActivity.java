package gigen.lite;

import android.app.Activity;
import android.app.Presentation;
import android.content.Context;
import android.content.Intent;
import android.database.Cursor;
import android.net.Uri;
import android.provider.OpenableColumns;
import android.hardware.display.DisplayManager;
import android.os.Bundle;
import android.view.Display;
import android.view.View;
import android.view.WindowManager;
import android.webkit.WebChromeClient;
import android.webkit.WebSettings;
import android.webkit.WebView;
import android.webkit.WebViewClient;

import gigen.lite.web.GigenRecordService;
import gigen.lite.web.GigenWebBridge;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.File;
import java.io.FileOutputStream;
import java.io.InputStream;

public class MainActivity extends Activity implements DisplayManager.DisplayListener {
    private static final int REQUEST_IMPORT_GAME = 7401;
    private DisplayManager displayManager;
    private WebView mainWebView;
    private GigenWebBridge mainBridge;
    private TvPresentation tvPresentation;

    @Override
    protected void onCreate(Bundle state) {
        super.onCreate(state);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        applyImmersive();

        displayManager = (DisplayManager) getSystemService(Context.DISPLAY_SERVICE);
        mainWebView = createWebView(this);
        mainBridge = new GigenWebBridge(this, "shell.html", new GigenWebBridge.ImportHandler() {
            @Override public void importGame() { runOnUiThread(() -> openGamePicker()); }
        });
        mainWebView.addJavascriptInterface(mainBridge, "GigenWeb");
        mainWebView.addJavascriptInterface(mainBridge, "Android");
        setContentView(mainWebView);
        mainWebView.loadUrl("file:///android_asset/shell.html");

        displayManager.registerDisplayListener(this, null);
        attachPresentationIfAvailable();
    }

    private void openGamePicker() {
        try {
            Intent intent = new Intent(Intent.ACTION_OPEN_DOCUMENT);
            intent.addCategory(Intent.CATEGORY_OPENABLE);
            intent.setType("text/html");
            intent.addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION);
            startActivityForResult(intent, REQUEST_IMPORT_GAME);
        } catch (Exception e) {
            sendImportResult(false, "", "PICKER_UNAVAILABLE: " + e.getMessage());
        }
    }

    @Override
    protected void onActivityResult(int requestCode, int resultCode, Intent data) {
        super.onActivityResult(requestCode, resultCode, data);
        if (requestCode != REQUEST_IMPORT_GAME) return;
        if (resultCode != RESULT_OK || data == null || data.getData() == null) {
            sendImportResult(false, "", "لم يتم اختيار ملف.");
            return;
        }
        Uri uri = data.getData();
        try {
            String displayName = getDisplayName(uri);
            String lower = displayName.toLowerCase(java.util.Locale.ROOT);
            if (!lower.endsWith(".html") && !lower.endsWith(".htm")) {
                throw new IllegalArgumentException("اختر ملف HTML فقط.");
            }
            File dir = new File(getFilesDir(), "imported-games");
            if (!dir.exists() && !dir.mkdirs()) throw new java.io.IOException("تعذر إنشاء مجلد الألعاب المستوردة.");
            String base = displayName.replaceAll("(?i)\\.(html|htm)$", "")
                    .toLowerCase(java.util.Locale.ROOT).replaceAll("[^a-z0-9_-]+", "-")
                    .replaceAll("^-+|-+$", "");
            if (base.isEmpty()) base = "game";
            String id = base + "-" + Long.toString(System.currentTimeMillis(), 36);
            File target = new File(dir, id + ".html");
            long total = 0;
            try (InputStream in = getContentResolver().openInputStream(uri);
                 FileOutputStream out = new FileOutputStream(target)) {
                if (in == null) throw new java.io.IOException("تعذر قراءة الملف المحدد.");
                byte[] buffer = new byte[8192];
                int n;
                while ((n = in.read(buffer)) != -1) {
                    total += n;
                    if (total > 20L * 1024L * 1024L) throw new java.io.IOException("حجم ملف HTML أكبر من 20 ميجابايت.");
                    out.write(buffer, 0, n);
                }
            }
            if (total == 0) throw new java.io.IOException("ملف HTML فارغ.");
            JSONArray games = readImportedIndex(dir);
            JSONObject item = new JSONObject();
            item.put("id", id);
            item.put("url", "gl-import:" + id);
            item.put("title", displayName.replaceAll("(?i)\\.(html|htm)$", ""));
            item.put("imported", true);
            games.put(item);
            try (FileOutputStream out = new FileOutputStream(new File(dir, "index.json"))) {
                out.write(games.toString().getBytes(java.nio.charset.StandardCharsets.UTF_8));
            }
            sendImportResult(true, id, "تم نقل اللعبة إلى مكتبة التجربة.");
        } catch (Exception e) {
            sendImportResult(false, "", e.getClass().getSimpleName() + ": " + e.getMessage());
        }
    }

    private JSONArray readImportedIndex(File dir) {
        File index = new File(dir, "index.json");
        if (!index.isFile()) return new JSONArray();
        try (InputStream in = new java.io.FileInputStream(index)) {
            java.io.ByteArrayOutputStream out = new java.io.ByteArrayOutputStream();
            byte[] buffer = new byte[4096];
            for (int n; (n = in.read(buffer)) != -1;) out.write(buffer, 0, n);
            return new JSONArray(out.toString("UTF-8"));
        } catch (Exception ignored) {
            return new JSONArray();
        }
    }

    private String getDisplayName(Uri uri) {
        String name = "game.html";
        try (Cursor c = getContentResolver().query(uri, null, null, null, null)) {
            if (c != null && c.moveToFirst()) {
                int i = c.getColumnIndex(OpenableColumns.DISPLAY_NAME);
                if (i >= 0) name = c.getString(i);
            }
        } catch (Exception ignored) {}
        return name == null ? "game.html" : name;
    }

    private void sendImportResult(boolean ok, String id, String message) {
        if (mainWebView == null) return;
        try {
            JSONObject result = new JSONObject();
            result.put("ok", ok);
            result.put("id", id);
            result.put("message", message);
            final String json = result.toString();
            mainWebView.post(() -> mainWebView.evaluateJavascript(
                    "window.__glImportResult && window.__glImportResult(" + json + ")", null));
        } catch (Exception ignored) {}
    }

    private WebView createWebView(Context context) {
        WebView web = new WebView(context);
        WebSettings settings = web.getSettings();
        settings.setJavaScriptEnabled(true);
        settings.setDomStorageEnabled(true);
        settings.setDatabaseEnabled(true);
        settings.setAllowFileAccess(true);
        settings.setAllowUniversalAccessFromFileURLs(true);
        settings.setAllowContentAccess(true);
        settings.setMediaPlaybackRequiresUserGesture(false);
        settings.setLoadsImagesAutomatically(true);
        settings.setMixedContentMode(WebSettings.MIXED_CONTENT_COMPATIBILITY_MODE);
        web.setWebViewClient(new WebViewClient());
        web.setWebChromeClient(new WebChromeClient());
        web.setOverScrollMode(View.OVER_SCROLL_NEVER);
        web.setFocusable(true);
        web.setFocusableInTouchMode(true);
        return web;
    }

    private void attachPresentationIfAvailable() {
        if (isFinishing() || tvPresentation != null || displayManager == null) return;
        Display[] displays = displayManager.getDisplays(DisplayManager.DISPLAY_CATEGORY_PRESENTATION);
        if (displays.length == 0) return;
        try {
            tvPresentation = new TvPresentation(this, displays[0]);
            tvPresentation.show();
        } catch (WindowManager.InvalidDisplayException ignored) {
            tvPresentation = null;
        }
    }

    private void detachPresentation() {
        if (tvPresentation != null) {
            tvPresentation.dismiss();
            tvPresentation = null;
        }
        GigenRecordService.setTarget(null);
    }

    private void applyImmersive() {
        getWindow().getDecorView().setSystemUiVisibility(
            View.SYSTEM_UI_FLAG_LAYOUT_STABLE
                | View.SYSTEM_UI_FLAG_LAYOUT_HIDE_NAVIGATION
                | View.SYSTEM_UI_FLAG_LAYOUT_FULLSCREEN
                | View.SYSTEM_UI_FLAG_HIDE_NAVIGATION
                | View.SYSTEM_UI_FLAG_FULLSCREEN
                | View.SYSTEM_UI_FLAG_IMMERSIVE_STICKY
        );
    }

    @Override
    public void onDisplayAdded(int displayId) {
        attachPresentationIfAvailable();
    }

    @Override
    public void onDisplayRemoved(int displayId) {
        if (tvPresentation != null && tvPresentation.getDisplay().getDisplayId() == displayId) {
            detachPresentation();
        }
    }

    @Override
    public void onDisplayChanged(int displayId) {
        attachPresentationIfAvailable();
    }

    @Override
    public void onBackPressed() {
        if (mainWebView != null && mainWebView.canGoBack()) mainWebView.goBack();
        else super.onBackPressed();
    }

    @Override
    protected void onDestroy() {
        if (displayManager != null) displayManager.unregisterDisplayListener(this);
        detachPresentation();
        if (mainBridge != null) mainBridge.stop();
        if (mainWebView != null) {
            mainWebView.loadUrl("about:blank");
            mainWebView.removeAllViews();
            mainWebView.destroy();
            mainWebView = null;
        }
        super.onDestroy();
    }

    private final class TvPresentation extends Presentation {
        private WebView tvWebView;
        private GigenWebBridge tvBridge;

        TvPresentation(Context context, Display display) {
            super(context, display);
        }

        @Override
        protected void onCreate(Bundle state) {
            super.onCreate(state);
            getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
            tvWebView = createWebView(MainActivity.this);
            tvBridge = new GigenWebBridge(MainActivity.this, "shell.html");
            tvWebView.addJavascriptInterface(tvBridge, "GigenWeb");
            setContentView(tvWebView);
            tvWebView.setBackgroundColor(android.graphics.Color.BLACK);
            tvWebView.loadUrl("file:///android_asset/shell.html?hdmi=1");
            tvWebView.postDelayed(() -> {
                if (tvWebView != null) GigenRecordService.setTarget(getWindow().getDecorView());
            }, 700);
        }

        @Override
        protected void onStop() {
            if (tvWebView != null) {
                tvWebView.loadUrl("about:blank");
                tvWebView.removeAllViews();
                tvWebView.destroy();
                tvWebView = null;
            }
            GigenRecordService.setTarget(null);
            super.onStop();
        }
    }
}
