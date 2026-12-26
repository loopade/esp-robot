package com.esprobot.capture;

import android.content.Context;
import android.hardware.usb.UsbDevice;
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
import org.openni.android.OpenNIHelper;

import java.io.ByteArrayOutputStream;
import java.nio.ByteBuffer;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.TimeoutException;
import java.util.zip.Deflater;

/** Astra Pro Plus 深度口（PID_060F），经 OpenNI Android 取 640x480 1mm 深度并无损压缩发送。 */
final class DepthOniSource {
    private static final String TAG = "DepthOniSource";
    static final int VID = 0x2BC5;
    static final int PID = 0x060F;
    private static final int WIDTH = 640;
    private static final int HEIGHT = 480;

    interface Listener {
        void onUsbChanged();
        void onError(String message);
    }

    private final OpenNIHelper helper;
    private final FrameSender sender;
    private final Listener listener;
    private Device device;
    private VideoStream depth;
    private Thread reader;
    private volatile boolean enabled;
    private volatile boolean sdkReady;
    private volatile long frames;
    private volatile String depthMirror = "unknown";

    DepthOniSource(Context context, FrameSender sender, Listener listener) {
        this.sender = sender;
        this.listener = listener;
        this.helper = new OpenNIHelper(context.getApplicationContext());
    }

    void setDepthMirror(String mirror) {
        this.depthMirror = mirror;
    }

    void start() {
        enabled = true;
        helper.requestDeviceOpen(deviceOpenListener);
    }

    void stop() {
        enabled = false;
        closeStream();
        if (sdkReady) {
            OpenNI.shutdown();
            sdkReady = false;
        }
    }

    void shutdown() {
        stop();
        helper.shutdown();
    }

    long frames() {
        return frames;
    }

    private final OpenNIHelper.DeviceOpenListener deviceOpenListener =
            new OpenNIHelper.DeviceOpenListener() {
                @Override
                public void onDeviceOpened(UsbDevice usbDevice) {
                    if (!enabled || usbDevice.getVendorId() != VID || usbDevice.getProductId() != PID) {
                        return;
                    }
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

                @Override
                public void onDeviceOpenFailed(String msg) {
                    listener.onError("OpenNI 权限/打开失败: " + msg);
                }

                @Override
                public void onDeviceNotFound() {
                    Log.i(TAG, "OpenNI 未发现深度设备");
                }
            };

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
