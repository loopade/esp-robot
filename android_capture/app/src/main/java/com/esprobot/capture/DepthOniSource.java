package com.esprobot.capture;

import android.app.PendingIntent;
import android.content.BroadcastReceiver;
import android.content.Context;
import android.content.Intent;
import android.content.IntentFilter;
import android.hardware.usb.UsbDevice;
import android.hardware.usb.UsbDeviceConnection;
import android.hardware.usb.UsbManager;
import android.os.Build;
import android.os.SystemClock;
import android.util.Log;

import org.openni.Device;
import org.openni.DeviceInfo;
import org.openni.OpenNI;
import org.openni.PixelFormat;
import org.openni.SensorType;
import org.openni.VideoFrameRef;
import org.openni.VideoMode;
import org.openni.VideoStream;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.nio.ByteBuffer;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.TimeoutException;
import java.util.zip.Deflater;

/**
 * Astra Pro Plus 深度口（PID_060F），经 OpenNI Android 取 640x480 1mm 深度并无损压缩发送。
 *
 * 不依赖厂商 OpenNIHelper：其构造函数使用两参 registerReceiver，在 Android 14+ 抛 SecurityException。
 * 这里自行完成等价的 ini 资产解压、USB 权限广播（RECEIVER_NOT_EXPORTED）与 OpenNI.SetUsbParam。
 */
final class DepthOniSource {
    private static final String TAG = "DepthOniSource";
    private static final String ACTION_USB_PERMISSION = "com.esprobot.capture.USB_PERMISSION";
    static final int VID = 0x2BC5;
    static final int PID = 0x060F;
    private static final int WIDTH = 640;
    private static final int HEIGHT = 480;

    interface Listener {
        void onUsbChanged();
        void onError(String message);
    }

    private final Context context;
    private final UsbManager usbManager;
    private final PendingIntent permissionIntent;
    private final FrameSender sender;
    private final Listener listener;
    private UsbDeviceConnection connection;
    private Device device;
    private VideoStream depth;
    private Thread reader;
    private volatile boolean enabled;
    private volatile boolean sdkReady;
    private volatile long frames;
    private volatile String depthMirror = "unknown";

    DepthOniSource(Context context, FrameSender sender, Listener listener) {
        this.context = context.getApplicationContext();
        this.sender = sender;
        this.listener = listener;
        this.usbManager = (UsbManager) this.context.getSystemService(Context.USB_SERVICE);
        int flags = Build.VERSION.SDK_INT >= Build.VERSION_CODES.S
                ? PendingIntent.FLAG_MUTABLE : 0;
        this.permissionIntent = PendingIntent.getBroadcast(this.context, 0,
                new Intent(ACTION_USB_PERMISSION).setPackage(this.context.getPackageName()), flags);
        System.loadLibrary("orbbecusb2");
        System.loadLibrary("OpenNI2");
        try {
            extractAssets();
        } catch (IOException e) {
            throw new IllegalStateException("OpenNI 资产解压失败", e);
        }
        IntentFilter filter = new IntentFilter(ACTION_USB_PERMISSION);
        filter.addAction(UsbManager.ACTION_USB_DEVICE_ATTACHED);
        filter.addAction(UsbManager.ACTION_USB_DEVICE_DETACHED);
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU) {
            this.context.registerReceiver(usbReceiver, filter, Context.RECEIVER_NOT_EXPORTED);
        } else {
            this.context.registerReceiver(usbReceiver, filter);
        }
    }

    void setDepthMirror(String mirror) {
        this.depthMirror = mirror;
    }

    void start() {
        enabled = true;
        UsbDevice target = findDevice();
        if (target == null) {
            listener.onError("OpenNI 未发现 PID_060F 深度设备");
            return;
        }
        if (usbManager.hasPermission(target)) {
            openOniDevice(target);
        } else {
            usbManager.requestPermission(target, permissionIntent);
        }
    }

    void stop() {
        enabled = false;
        closeStream();
        if (sdkReady) {
            OpenNI.shutdown();
            sdkReady = false;
        }
        if (connection != null) {
            connection.close();
            connection = null;
        }
    }

    void shutdown() {
        stop();
        try {
            context.unregisterReceiver(usbReceiver);
        } catch (IllegalArgumentException ignored) {
            // 已注销
        }
    }

    long frames() {
        return frames;
    }

    private UsbDevice findDevice() {
        if (usbManager == null) return null;
        for (UsbDevice d : usbManager.getDeviceList().values()) {
            if (isTarget(d)) return d;
        }
        return null;
    }

    private static boolean isTarget(UsbDevice d) {
        return d != null && d.getVendorId() == VID && d.getProductId() == PID;
    }

    private void extractAssets() throws IOException {
        String[] names = context.getAssets().list("openni");
        if (names == null) return;
        for (String name : names) {
            context.deleteFile(name);
            try (InputStream in = context.getAssets().open("openni/" + name);
                 FileOutputStream out = context.openFileOutput(name, Context.MODE_PRIVATE)) {
                copy(in, out);
            }
        }
        // Android 10+ nativeLibraryDir 不在 /data/data/<pkg>/lib，OpenNI 原生层只在
        // /data/data/<pkg>/lib、/files 与 /system/lib 查找驱动 so，需复制到 filesDir。
        String nativeDir = context.getApplicationInfo().nativeLibraryDir;
        for (String driver : new String[]{"libOniFile.so", "liborbbec.so"}) {
            File src = new File(nativeDir, driver);
            if (!src.exists()) {
                throw new IOException("缺少 OpenNI 驱动: " + src);
            }
            context.deleteFile(driver);
            try (InputStream in = new FileInputStream(src);
                 FileOutputStream out = context.openFileOutput(driver, Context.MODE_PRIVATE)) {
                copy(in, out);
            }
        }
    }

    private static void copy(InputStream in, FileOutputStream out) throws IOException {
        byte[] buf = new byte[8192];
        int n;
        while ((n = in.read(buf)) > 0) {
            out.write(buf, 0, n);
        }
    }

    private final BroadcastReceiver usbReceiver = new BroadcastReceiver() {
        @Override
        public void onReceive(Context ctx, Intent intent) {
            String action = intent.getAction();
            if (ACTION_USB_PERMISSION.equals(action)) {
                UsbDevice d = intent.getParcelableExtra(UsbManager.EXTRA_DEVICE);
                if (d != null && intent.getBooleanExtra(UsbManager.EXTRA_PERMISSION_GRANTED, false)) {
                    if (enabled) openOniDevice(d);
                } else {
                    listener.onError("OpenNI 深度 USB 权限被拒绝");
                }
            } else if (UsbManager.ACTION_USB_DEVICE_DETACHED.equals(action)) {
                UsbDevice d = intent.getParcelableExtra(UsbManager.EXTRA_DEVICE);
                if (isTarget(d)) {
                    closeStream();
                    listener.onUsbChanged();
                }
            } else if (UsbManager.ACTION_USB_DEVICE_ATTACHED.equals(action)) {
                UsbDevice d = intent.getParcelableExtra(UsbManager.EXTRA_DEVICE);
                if (isTarget(d) && enabled) {
                    start();
                }
            }
        }
    };

    /** 与厂商 OpenNIHelper.openDevice 等价：先 SetUsbParam，再 initialize 与枚举。 */
    private void openOniDevice(UsbDevice usbDevice) {
        if (!enabled || !isTarget(usbDevice)) return;
        if (connection != null) {
            connection.close();
            connection = null;
        }
        connection = usbManager.openDevice(usbDevice);
        if (connection == null) {
            listener.onError("OpenNI 深度 USB 打开失败");
            return;
        }
        OpenNI.SetUsbParam(connection.getFileDescriptor(), usbDevice.getDeviceName());
        listener.onUsbChanged();
        if (!sdkReady) {
            OpenNI.setLogMinSeverity(3);
            OpenNI.setLogAndroidOutput(true);
            OpenNI.initialize();
            sdkReady = true;
        }
        List<DeviceInfo> infos = OpenNI.enumerateDevices();
        for (DeviceInfo info : infos) {
            if (info.getUsbProductId() == PID) {
                try {
                    closeStream();
                    device = Device.open();
                    depth = VideoStream.create(device, SensorType.DEPTH);
                    boolean found = false;
                    for (VideoMode mode : depth.getSensorInfo().getSupportedVideoModes()) {
                        if (mode.getResolutionX() == WIDTH
                                && mode.getResolutionY() == HEIGHT
                                && mode.getPixelFormat() == PixelFormat.DEPTH_1_MM) {
                            depth.setVideoMode(mode);
                            found = true;
                            break;
                        }
                    }
                    if (!found) {
                        listener.onError("OpenNI 无 640x480 DEPTH_1_MM 模式");
                        closeStream();
                        return;
                    }
                    startReader();
                    Log.i(TAG, "OpenNI 深度 640x480 DEPTH_1_MM 已启动");
                } catch (Exception e) {
                    Log.e(TAG, "深度打开失败", e);
                    listener.onError("深度打开失败: " + e.getMessage());
                    closeStream();
                }
                return;
            }
        }
        listener.onError("OpenNI 未枚举到 PID_060F");
    }

    private void startReader() {
        if (depth == null) {
            return;
        }
        reader = new Thread(() -> {
            final List<VideoStream> streams = new ArrayList<>();
            streams.add(depth);
            try {
                depth.start();
                while (enabled && depth != null) {
                    try {
                        OpenNI.waitForAnyStream(streams, 2000);
                    } catch (TimeoutException e) {
                        continue;
                    }
                    VideoFrameRef ref = depth.readFrame();
                    if (ref == null) {
                        continue;
                    }
                    final long capturedAtNs = SystemClock.elapsedRealtimeNanos();
                    final long wallClockMs = System.currentTimeMillis();
                    final long deviceClockNs = ref.getTimestamp();
                    ByteBuffer buf = ref.getData();
                    byte[] raw = new byte[buf.remaining()];
                    buf.get(raw);
                    ref.release();
                    if (raw.length == WIDTH * HEIGHT * 2) {
                        sender.depth(capturedAtNs, wallClockMs, deviceClockNs,
                                WIDTH, HEIGHT, WIDTH * 2, zlib(raw), depthMirror);
                        frames++;
                    }
                }
            } catch (Exception e) {
                Log.e(TAG, "深度读取异常", e);
                listener.onError("深度读取异常: " + e.getMessage());
            } finally {
                closeStream();
                listener.onUsbChanged();
            }
        }, "oni-depth-reader");
        reader.start();
    }

    private void closeStream() {
        if (reader != null) {
            reader.interrupt();
            reader = null;
        }
        try {
            if (depth != null) {
                depth.stop();
                depth.destroy();
            }
        } catch (Exception e) {
            Log.w(TAG, "closeStream", e);
        } finally {
            depth = null;
        }
        try {
            if (device != null) {
                device.close();
            }
        } catch (Exception e) {
            Log.w(TAG, "device.close", e);
        } finally {
            device = null;
        }
    }

    private static byte[] zlib(byte[] raw) {
        Deflater def = new Deflater(1);
        def.setInput(raw);
        def.finish();
        ByteArrayOutputStream out = new ByteArrayOutputStream(raw.length / 2);
        byte[] buf = new byte[8192];
        while (!def.finished()) {
            int n = def.deflate(buf);
            if (n <= 0) {
                break;
            }
            out.write(buf, 0, n);
        }
        def.end();
        return out.toByteArray();
    }
}
