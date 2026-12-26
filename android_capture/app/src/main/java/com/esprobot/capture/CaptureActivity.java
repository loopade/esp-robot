package com.esprobot.capture;

import android.Manifest;
import android.app.Activity;
import android.content.BroadcastReceiver;
import android.content.pm.PackageManager;
import android.content.Context;
import android.content.Intent;
import android.content.IntentFilter;
import android.graphics.SurfaceTexture;
import android.os.BatteryManager;
import android.os.Build;
import android.os.Bundle;
import android.os.SystemClock;
import android.util.Log;
import android.view.TextureView;
import android.widget.TextView;
import android.widget.Toast;

import org.json.JSONException;
import org.json.JSONObject;

import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;
import java.util.Timer;
import java.util.TimerTask;

/**
 * 零参数自动采集：自动发现 PC、自动连接、自动 RGB-D 双流采集并推流。
 * 深度镜像与 UV 顺序按项目实测契约固定，不在界面暴露配置。
 * 仅采集与无线发送；不做手机推理、导航或运动控制。
 */
public class CaptureActivity extends Activity {
    private static final String TAG = "CaptureActivity";
    private static final int DEFAULT_PORT = 8898;
    private static final String DEPTH_MIRROR = "horizontal";
    private static final int REQ_CAMERA = 1;

    private TextView statusView;
    private TextureView previewView;

    private Discovery discovery;
    private FrameSender sender;
    private RgbUvcSource rgb;
    private DepthOniSource depth;
    private Timer telemetryTimer;
    private long startedAtNs;
    private long lastRgbFrames;
    private long lastDepthFrames;
    private long lastRgbCallbacks;
    private float batteryTempC = Float.NaN;
    private int batteryPct = -1;

    private final BroadcastReceiver batteryReceiver = new BroadcastReceiver() {
        @Override
        public void onReceive(Context context, Intent intent) {
            batteryPct = intent.getIntExtra(BatteryManager.EXTRA_LEVEL, -1);
            int scale = intent.getIntExtra(BatteryManager.EXTRA_SCALE, 100);
            if (batteryPct >= 0 && scale > 0) {
                batteryPct = Math.round(batteryPct * 100f / scale);
            }
            batteryTempC = intent.getIntExtra(BatteryManager.EXTRA_TEMPERATURE, -1) / 10f;
        }
    };

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        setContentView(R.layout.activity_capture);
        statusView = findViewById(R.id.status);
        previewView = findViewById(R.id.preview);
        previewView.setKeepScreenOn(true);
        registerReceiver(batteryReceiver, new IntentFilter(Intent.ACTION_BATTERY_CHANGED));
        discovery = new Discovery(this, (host, port) -> runOnUiThread(() -> {
            connectSender(host, port);
            startCapture();
        }));
        if (checkSelfPermission(Manifest.permission.CAMERA) != PackageManager.PERMISSION_GRANTED) {
            requestPermissions(new String[]{Manifest.permission.CAMERA}, REQ_CAMERA);
        }
    }

    @Override
    public void onRequestPermissionsResult(int requestCode, String[] permissions, int[] grantResults) {
        if (requestCode == REQ_CAMERA) {
            boolean granted = grantResults.length > 0 && grantResults[0] == PackageManager.PERMISSION_GRANTED;
            statusView.setText(granted ? "相机权限已授予，等待 PC 自动发现…"
                    : "缺少相机权限：Android 11+ 访问 UVC 设备必须允许相机权限");
            if (granted) {
                startCapture();
            }
        }
    }

    @Override
    protected void onDestroy() {
        stopCapture();
        if (sender != null) {
            sender.close();
            sender = null;
        }
        if (discovery != null) {
            discovery.close();
            discovery = null;
        }
        unregisterReceiver(batteryReceiver);
        super.onDestroy();
    }

    private void connectSender(String host, int port) {
        if (sender != null) return;
        String sessionId = "b-" + new SimpleDateFormat("yyyyMMdd-HHmmss", Locale.ROOT).format(new Date());
        sender = new FrameSender(host, port > 0 ? port : DEFAULT_PORT, sessionId,
                cmd -> runOnUiThread(() -> {
                    if ("start".equals(cmd)) {
                        startCapture();
                    } else if ("stop".equals(cmd)) {
                        stopCapture();
                    }
                }));
        sender.hello(deviceInfo());
    }

    private void startCapture() {
        if (rgb != null || depth != null || sender == null) return;
        if (checkSelfPermission(Manifest.permission.CAMERA) != PackageManager.PERMISSION_GRANTED) {
            statusView.setText("等待相机权限授予…");
            return;
        }
        startedAtNs = SystemClock.elapsedRealtimeNanos();
        lastRgbFrames = 0;
        lastDepthFrames = 0;
        lastRgbCallbacks = 0;

        SurfaceTexture surface = previewView.getSurfaceTexture();
        if (surface == null) {
            previewView.setSurfaceTextureListener(new TextureView.SurfaceTextureListener() {
                @Override
                public void onSurfaceTextureAvailable(SurfaceTexture s, int w, int h) {
                    if (rgb == null && depth == null) {
                        createSources(s);
                    }
                }
                @Override public void onSurfaceTextureSizeChanged(SurfaceTexture s, int w, int h) {}
                @Override public boolean onSurfaceTextureDestroyed(SurfaceTexture s) { return true; }
                @Override public void onSurfaceTextureUpdated(SurfaceTexture s) {}
            });
        } else {
            createSources(surface);
        }
        telemetryTimer = new Timer("telemetry", true);
        telemetryTimer.scheduleAtFixedRate(new TimerTask() {
            @Override public void run() { runOnUiThread(CaptureActivity.this::refreshStatus); }
        }, 1000, 1000);
    }

    private void createSources(SurfaceTexture surface) {
        SourceListener listener = new SourceListener();
        rgb = new RgbUvcSource(this, surface, sender, listener);
        rgb.setDepthMirror(DEPTH_MIRROR);
        rgb.setYuvSwap(false);
        rgb.start();
        depth = new DepthOniSource(this, sender, listener);
        depth.setDepthMirror(DEPTH_MIRROR);
        depth.start();
        // 源创建完成后再更新一次 hello，使 PC 网页的 capture_active 反映真实采集状态
        sender.hello(deviceInfo());
    }

    private void stopCapture() {
        if (telemetryTimer != null) {
            telemetryTimer.cancel();
            telemetryTimer = null;
        }
        if (depth != null) {
            depth.shutdown();
            depth = null;
        }
        if (rgb != null) {
            rgb.shutdown();
            rgb = null;
        }
        if (sender != null) {
            sender.hello(deviceInfo());
            statusView.setText("已连接 " + sender.status());
        }
    }

    private JSONObject deviceInfo() {
        JSONObject o = new JSONObject();
        try {
            o.put("phone", Build.MODEL);
            o.put("android", Build.VERSION.RELEASE);
            o.put("abi", Build.SUPPORTED_ABIS[0]);
            o.put("app", "esp_robot_capture 0.3.0");
            o.put("mode", "rgbd");
            o.put("depth_mirror", DEPTH_MIRROR);
            o.put("remote_control", true);
            o.put("capture_active", rgb != null || depth != null);
        } catch (JSONException e) {
            Log.w(TAG, "deviceInfo", e);
        }
        return o;
    }

    private void refreshStatus() {
        if (sender == null) {
            return;
        }
        long rgbFrames = rgb == null ? 0 : rgb.frames();
        long rgbCallbacks = rgb == null ? 0 : rgb.callbacks();
        long depthFrames = depth == null ? 0 : depth.frames();
        double sec = Math.max(0.001, (SystemClock.elapsedRealtimeNanos() - startedAtNs) / 1e9);
        if (rgb == null && depth == null) {
            statusView.setText("等待相机就绪… " + sender.status());
            return;
        }
        JSONObject telemetry = new JSONObject();
        try {
            telemetry.put("rgb_fps", (rgbFrames - lastRgbFrames));
            telemetry.put("rgb_callback_fps", (rgbCallbacks - lastRgbCallbacks));
            telemetry.put("depth_fps", (depthFrames - lastDepthFrames));
            telemetry.put("rgb_frames", rgbFrames);
            telemetry.put("rgb_callback_frames", rgbCallbacks);
            telemetry.put("depth_frames", depthFrames);
            telemetry.put("dropped_frames", sender.dropped());
            telemetry.put("generation", sender.generation());
            telemetry.put("battery_pct", batteryPct);
            telemetry.put("battery_temp_c", Float.isNaN(batteryTempC) ? null : batteryTempC);
            telemetry.put("elapsed_s", sec);
            sender.telemetry(telemetry);
        } catch (JSONException e) {
            Log.w(TAG, "telemetry", e);
        }
        lastRgbFrames = rgbFrames;
        lastRgbCallbacks = rgbCallbacks;
        lastDepthFrames = depthFrames;
        statusView.setText(String.format(Locale.ROOT,
                "连接: %s\nRGB: %d 帧 (%.1f fps)  深度: %d 帧 (%.1f fps)\n"
                        + "代次: %d  丢弃: %d  电量: %d%%  温度: %.1f°C",
                sender.status(), rgbFrames, rgbFrames / sec, depthFrames, depthFrames / sec,
                sender.generation(), sender.dropped(), batteryPct, batteryTempC));
    }

    private final class SourceListener implements RgbUvcSource.Listener, DepthOniSource.Listener {
        @Override public void onUsbChanged() {
            // USBMonitor / OpenNI 回调在后台线程，UI 更新必须切回主线程
            runOnUiThread(() -> {
                if (sender != null) {
                    sender.nextGeneration();
                    refreshStatus();
                }
            });
        }
        @Override public void onError(String message) {
            Log.w(TAG, message);
            runOnUiThread(() -> Toast.makeText(CaptureActivity.this, message, Toast.LENGTH_LONG).show());
        }
    }
}
