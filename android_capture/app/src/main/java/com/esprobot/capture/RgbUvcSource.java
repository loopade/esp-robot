package com.esprobot.capture;

import android.graphics.ImageFormat;
import android.graphics.SurfaceTexture;
import android.graphics.YuvImage;
import android.hardware.usb.UsbDevice;
import android.os.SystemClock;
import android.util.Log;

import com.serenegiant.usb.IFrameCallback;
import com.serenegiant.usb.USBMonitor;
import com.serenegiant.usb.UVCCamera;

import java.io.ByteArrayOutputStream;
import java.nio.ByteBuffer;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/** Astra Pro Plus 独立 UVC 彩色口（PID_050F），经 UVCCamera 取帧并编码 JPEG。 */
final class RgbUvcSource {
    private static final String TAG = "RgbUvcSource";
    static final int VID = 0x2BC5;
    static final int PID = 0x050F;
    static final int WIDTH = 640;
    static final int HEIGHT = 480;

    interface Listener {
        void onUsbChanged();
        void onError(String message);
    }

    private final USBMonitor usbMonitor;
    private final FrameSender sender;
    private final SurfaceTexture surfaceTexture;
    private final Listener listener;
    private final ExecutorService encoder = Executors.newSingleThreadExecutor();

    private USBMonitor.UsbControlBlock controlBlock;
    private UVCCamera camera;
    private volatile boolean enabled;
    private volatile long frames;
    private volatile long callbacks;
    private volatile String depthMirror = "unknown";
    private volatile boolean yuvSwap;

    RgbUvcSource(android.content.Context context, SurfaceTexture surfaceTexture,
                 FrameSender sender, Listener listener) {
        this.surfaceTexture = surfaceTexture;
        this.sender = sender;
        this.listener = listener;
        this.usbMonitor = new USBMonitor(context.getApplicationContext(), connectListener);
    }

    void setDepthMirror(String mirror) {
        this.depthMirror = mirror;
    }

    void setYuvSwap(boolean swap) {
        this.yuvSwap = swap;
    }

    void start() {
        enabled = true;
        usbMonitor.register();
        for (UsbDevice d : usbMonitor.getDeviceList()) {
            if (isTarget(d)) {
                attach(d);
                break;
            }
        }
    }

    /** 必须先经 USBMonitor 请求授权；授权回调触发 onConnect，直接 openDevice 会抛 SecurityException。 */
    private void attach(UsbDevice device) {
        if (!enabled || !isTarget(device)) return;
        try {
            if (usbMonitor.hasPermission(device)) {
                // 已授权时 openDevice 直接返回 controlBlock，不会触发 onConnect
                USBMonitor.UsbControlBlock block = usbMonitor.openDevice(device);
                if (block != null) {
                    openCamera(device, block);
                }
            } else {
                usbMonitor.requestPermission(device);
            }
        } catch (SecurityException | IllegalStateException e) {
            Log.w(TAG, "USB attach", e);
            listener.onError("UVC 权限不足: " + e.getMessage());
        }
    }

    void stop() {
        enabled = false;
        closeCamera();
        usbMonitor.unregister();
    }

    void shutdown() {
        stop();
        encoder.shutdownNow();
    }

    long frames() {
        return frames;
    }

    /** UVC 回调计数，用于区分采集端限速与 JPEG 编码/发送限速。 */
    long callbacks() {
        return callbacks;
    }

    private static boolean isTarget(UsbDevice d) {
        return d != null && d.getVendorId() == VID && d.getProductId() == PID;
    }

    private final USBMonitor.OnDeviceConnectListener connectListener =
            new USBMonitor.OnDeviceConnectListener() {
                @Override
                public void onAttach(UsbDevice device) {
                    if (isTarget(device)) {
                        attach(device);
                        listener.onUsbChanged();
                    }
                }

                @Override
                public void onDettach(UsbDevice device) {
                    if (isTarget(device)) {
                        closeCamera();
                        listener.onUsbChanged();
                    }
                }

                @Override
                public void onConnect(UsbDevice device, USBMonitor.UsbControlBlock block, boolean createNew) {
                    if (isTarget(device) && enabled) {
                        openCamera(device, block);
                    }
                }

                @Override
                public void onDisconnect(UsbDevice device, USBMonitor.UsbControlBlock block) {
                    if (isTarget(device)) {
                        closeCamera();
                        listener.onUsbChanged();
                    }
                }

                @Override
                public void onCancel(UsbDevice device) {
                    if (isTarget(device)) {
                        listener.onError("UVC 权限被拒绝或取消");
                    }
                }
            };

    private void openCamera(UsbDevice device, USBMonitor.UsbControlBlock block) {
        if (!enabled || !isTarget(device)) {
            return;
        }
        closeCamera();
        try {
            controlBlock = block;
            camera = new UVCCamera();
            camera.open(controlBlock);
            camera.setPreviewSize(WIDTH, HEIGHT, UVCCamera.FRAME_FORMAT_MJPEG);
            camera.setFrameCallback(this::onFrame, UVCCamera.PIXEL_FORMAT_YUV420SP);
            camera.setPreviewTexture(surfaceTexture);
            camera.startPreview();
            Log.i(TAG, "UVC RGB 640x480 MJPEG 已启动");
        } catch (Exception e) {
            Log.e(TAG, "UVC 打开失败 device=" + device.getDeviceName()
                    + " vid=" + Integer.toHexString(device.getVendorId())
                    + " pid=" + Integer.toHexString(device.getProductId()), e);
            closeCamera();
            listener.onError("UVC 打开失败: " + e.getMessage());
        }
    }

    private void closeCamera() {
        try {
            if (camera != null) {
                camera.stopPreview();
                camera.close();
                camera.destroy();
            }
        } catch (Exception e) {
            Log.w(TAG, "closeCamera", e);
        } finally {
            camera = null;
        }
        if (controlBlock != null) {
            controlBlock.close();
            controlBlock = null;
        }
    }

    private void onFrame(ByteBuffer buffer) {
        if (!enabled) {
            return;
        }
        final long capturedAtNs = SystemClock.elapsedRealtimeNanos();
        final long wallClockMs = System.currentTimeMillis();
        callbacks++;
        byte[] yuv = new byte[buffer.remaining()];
        buffer.get(yuv);
        encoder.execute(() -> encodeAndSend(yuv, capturedAtNs, wallClockMs));
    }

    private void encodeAndSend(byte[] yuv, long capturedAtNs, long wallClockMs) {
        if (!enabled || yuv.length < WIDTH * HEIGHT * 3 / 2) {
            return;
        }
        byte[] nv21 = yuv;
        if (yuvSwap) {
            nv21 = new byte[yuv.length];
            System.arraycopy(yuv, 0, nv21, 0, WIDTH * HEIGHT);
            for (int i = WIDTH * HEIGHT; i < yuv.length; i += 2) {
                nv21[i] = yuv[i + 1];
                nv21[i + 1] = yuv[i];
            }
        }
        ByteArrayOutputStream out = new ByteArrayOutputStream();
        YuvImage image = new YuvImage(nv21, ImageFormat.NV21, WIDTH, HEIGHT, null);
        if (!image.compressToJpeg(new android.graphics.Rect(0, 0, WIDTH, HEIGHT), 85, out)) {
            return;
        }
        sender.rgb(capturedAtNs, wallClockMs, WIDTH, HEIGHT, WIDTH, out.toByteArray(), depthMirror);
        frames++;
    }
}
