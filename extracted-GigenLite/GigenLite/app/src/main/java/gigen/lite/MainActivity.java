package gigen.lite;

import android.app.Activity;
import android.app.Presentation;
import android.content.Context;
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

public class MainActivity extends Activity implements DisplayManager.DisplayListener {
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
        mainBridge = new GigenWebBridge(this, "shell.html");
        mainWebView.addJavascriptInterface(mainBridge, "GigenWeb");
        setContentView(mainWebView);
        mainWebView.loadUrl("file:///android_asset/shell.html");

        displayManager.registerDisplayListener(this, null);
        attachPresentationIfAvailable();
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
