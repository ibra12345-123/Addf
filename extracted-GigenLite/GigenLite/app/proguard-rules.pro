# Keep JavaScript bridge methods exposed to WebView.
-keepclassmembers class gigen.lite.web.GigenWebBridge {
    @android.webkit.JavascriptInterface <methods>;
}
-keep class gigen.lite.web.GigenServer { *; }
-keep class gigen.lite.web.GigenRecordActivity { *; }
-keep class gigen.lite.web.GigenRecordService { *; }
