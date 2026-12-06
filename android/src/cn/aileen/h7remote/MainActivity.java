package cn.aileen.h7remote;

import android.Manifest;
import android.app.Activity;
import android.bluetooth.BluetoothAdapter;
import android.bluetooth.BluetoothDevice;
import android.bluetooth.BluetoothManager;
import android.bluetooth.BluetoothSocket;
import android.content.Intent;
import android.content.pm.PackageManager;
import android.os.Build;
import android.os.Bundle;
import android.provider.Settings;
import android.view.WindowInsets;
import android.webkit.JavascriptInterface;
import android.webkit.WebResourceRequest;
import android.webkit.WebView;
import android.webkit.WebViewClient;
import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;
import java.io.IOException;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.UUID;

public final class MainActivity extends Activity {
    private static final int NEARBY_PERMISSION = 31;
    private static final String PAGE = "file:///android_asset/index.html";
    private static final UUID SPP = UUID.fromString("00001101-0000-1000-8000-00805F9B34FB");
    private static final int BACKGROUND = 0xff0d131b;
    private WebView web;
    private BluetoothAdapter adapter;
    private volatile ControlSession session;
    private boolean foreground;
    private int generation;

    @Override public void onCreate(Bundle saved) {
        super.onCreate(saved);
        BluetoothManager manager = getSystemService(BluetoothManager.class);
        adapter = manager == null ? null : manager.getAdapter();
        web = new WebView(this);
        web.setBackgroundColor(BACKGROUND);
        web.getSettings().setJavaScriptEnabled(true);
        web.getSettings().setAllowFileAccess(false);
        web.getSettings().setAllowContentAccess(false);
        web.getSettings().setBlockNetworkLoads(true);
        web.addJavascriptInterface(new Bridge(), "H7");
        web.setWebViewClient(new WebViewClient() {
            @Override public boolean shouldOverrideUrlLoading(WebView view, String url) {
                return !PAGE.equals(url);
            }
            @Override public boolean shouldOverrideUrlLoading(WebView view, WebResourceRequest request) {
                return !PAGE.equals(request.getUrl().toString());
            }
            @Override public void onPageFinished(WebView view, String url) {
                if (PAGE.equals(url)) paired(false);
            }
        });
        getWindow().setStatusBarColor(BACKGROUND);
        getWindow().setNavigationBarColor(BACKGROUND);
        if (Build.VERSION.SDK_INT >= 29) getWindow().setNavigationBarContrastEnforced(false);
        if (Build.VERSION.SDK_INT >= 35) {
            // Android 15 的边到边窗口由原生容器留出状态栏、刘海与导航区域。
            web.setOnApplyWindowInsetsListener((view, windowInsets) -> {
                android.graphics.Insets insets = windowInsets.getInsets(
                        WindowInsets.Type.systemBars() | WindowInsets.Type.displayCutout());
                view.setPadding(insets.left, insets.top, insets.right, insets.bottom);
                return WindowInsets.CONSUMED;
            });
        }
        getWindow().addFlags(android.view.WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        setContentView(web);
        web.loadUrl(PAGE);
    }

    private void event(String kind, String value) {
        if (web != null) {
            web.evaluateJavascript("window.remoteEvent(" + JSONObject.quote(kind) + ","
                    + JSONObject.quote(value) + ")", null);
        }
    }

    private boolean permitted(boolean ask) {
        if (Build.VERSION.SDK_INT < 31 ||
                checkSelfPermission(Manifest.permission.BLUETOOTH_CONNECT) == PackageManager.PERMISSION_GRANTED) {
            return true;
        }
        if (ask) requestPermissions(new String[]{Manifest.permission.BLUETOOTH_CONNECT}, NEARBY_PERMISSION);
        return false;
    }

    private void paired(boolean ask) {
        if (!foreground || !permitted(ask)) return;
        JSONArray result = new JSONArray();
        try {
            if (adapter == null || !adapter.isEnabled()) {
                if (ask) event("notice", "请在系统设置中打开蓝牙。");
            } else {
                List<BluetoothDevice> devices = new ArrayList<>(adapter.getBondedDevices());
                Collections.sort(devices, (first, second) -> deviceName(first).compareToIgnoreCase(deviceName(second)));
                for (BluetoothDevice device : devices) {
                    result.put(new JSONObject().put("name", deviceName(device)).put("address", device.getAddress()));
                }
                if (devices.isEmpty() && ask) event("notice", "请先在系统蓝牙中配对 JDY-31。");
            }
        } catch (SecurityException | JSONException error) {
            if (ask) event("notice", "无法读取已配对设备，请检查蓝牙权限。");
        }
        event("devices", result.toString());
    }

    private static String deviceName(BluetoothDevice device) {
        String name = device.getName();
        return name == null || name.trim().isEmpty() ? device.getAddress() : name;
    }

    @Override public void onRequestPermissionsResult(int code, String[] permissions, int[] result) {
        super.onRequestPermissionsResult(code, permissions, result);
        if (code != NEARBY_PERMISSION) return;
        if (result.length != 0 && result[0] == PackageManager.PERMISSION_GRANTED) paired(false);
        else event("notice", "需要「附近的设备」权限才能连接 JDY-31。");
    }

    private void connect(String address) {
        if (!foreground || session != null || !permitted(true)) return;
        try {
            if (adapter == null || !adapter.isEnabled()) {
                event("notice", "请在系统设置中打开蓝牙。");
                return;
            }
            BluetoothDevice selected = null;
            for (BluetoothDevice device : adapter.getBondedDevices()) {
                if (device.getAddress().equals(address)) selected = device;
            }
            if (selected == null) {
                event("notice", "请先配对并选择 JDY-31。");
                return;
            }
            BluetoothSocket socket = selected.createRfcommSocketToServiceRecord(SPP);
            int id = ++generation;
            ControlSession current = new ControlSession(new ControlSession.Link() {
                @Override public void connect() throws IOException { socket.connect(); }
                @Override public java.io.InputStream input() throws IOException { return socket.getInputStream(); }
                @Override public java.io.OutputStream output() throws IOException { return socket.getOutputStream(); }
                @Override public void close() throws IOException { socket.close(); }
            }, (kind, value) -> runOnUiThread(() -> {
                if (id != generation) return;
                if (kind.equals("disconnected")) session = null;
                event(kind, value);
            }));
            session = current;
            event("connecting", deviceName(selected));
            new Thread(current, "h7-spp").start();
        } catch (IOException | SecurityException error) {
            event("notice", "无法打开蓝牙串口，请确认模块已配对。");
        }
    }

    private void disconnect(boolean immediate) {
        ControlSession current = session;
        if (current == null) return;
        if (!immediate) {
            current.disconnect();
            return;
        }
        ++generation;
        session = null;
        current.close();
        event("disconnected", "");
    }

    public final class Bridge {
        @JavascriptInterface public void devices() { runOnUiThread(() -> paired(true)); }
        @JavascriptInterface public void settings() {
            runOnUiThread(() -> startActivity(new Intent(Settings.ACTION_BLUETOOTH_SETTINGS)));
        }
        @JavascriptInterface public void connect(String address) { runOnUiThread(() -> MainActivity.this.connect(address)); }
        @JavascriptInterface public void disconnect() { runOnUiThread(() -> MainActivity.this.disconnect(false)); }
        @JavascriptInterface public boolean configure(int mask, int invert) {
            ControlSession current = session;
            return current != null && current.configure(mask, invert);
        }
        @JavascriptInterface public boolean begin(int direction, int level) {
            ControlSession current = session;
            return current != null && current.begin(direction, level);
        }
        @JavascriptInterface public void touch() {
            ControlSession current = session;
            if (current != null) current.touch();
        }
        @JavascriptInterface public void stop() {
            ControlSession current = session;
            if (current != null) current.stop();
        }
        @JavascriptInterface public boolean arm(int axis, int angle) {
            ControlSession current = session;
            return current != null && current.arm(axis, angle);
        }
        @JavascriptInterface public boolean encoders() {
            ControlSession current = session;
            return current != null && current.readEncoders();
        }
    }

    @Override protected void onResume() {
        super.onResume();
        foreground = true;
        paired(false);
    }

    @Override public void onWindowFocusChanged(boolean hasFocus) {
        super.onWindowFocusChanged(hasFocus);
        ControlSession current = session;
        if (!hasFocus && current != null) current.stop();
    }

    @Override protected void onPause() {
        foreground = false;
        disconnect(false);
        super.onPause();
    }

    @Override protected void onDestroy() {
        disconnect(true);
        if (web != null) {
            web.removeJavascriptInterface("H7");
            web.destroy();
            web = null;
        }
        super.onDestroy();
    }
}
