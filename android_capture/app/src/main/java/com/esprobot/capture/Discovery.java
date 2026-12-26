package com.esprobot.capture;

import android.content.Context;
import android.net.wifi.WifiManager;
import android.os.Build;
import android.os.PowerManager;
import android.util.Log;

import org.json.JSONObject;

import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.InetAddress;
import java.net.InetSocketAddress;
import java.nio.charset.StandardCharsets;
import java.util.Timer;
import java.util.TimerTask;

/**
 * 复用项目既有的 IPv4 多播组 239.255.42.99（独立端口 4212，不干扰 4210 指令/4211 遥测发现）。
 * 手机 App 主动上报 bcapture_probe，PC 接收端按来源地址单播回 bcapture_offer（含 PC 局域网 IP 与端口），
 * 手机据此自动填入服务器地址，无需手填或 adb 取运行时地址。
 */
final class Discovery {
    private static final String TAG = "Discovery";
    static final String GROUP = "239.255.42.99";
    static final int PORT = 4212;
    private static final long INTERVAL_MS = 1000;

    interface Listener {
        void onOffer(String host, int port);
    }

    private final Listener listener;
    private final WifiManager.MulticastLock lock;
    private final WifiManager.WifiLock wifiLock;
    private final PowerManager.WakeLock wakeLock;
    private final DatagramSocket socket;
    private Timer timer;
    private volatile boolean running = true;
    private String lastOffer = "";

    Discovery(Context context, Listener listener) {
        this.listener = listener;
        WifiManager wifi = (WifiManager) context.getSystemService(Context.WIFI_SERVICE);
        this.lock = wifi == null ? null : wifi.createMulticastLock("esp_robot_capture");
        if (this.lock != null) {
            this.lock.setReferenceCounted(true);
            this.lock.acquire();
        }
        this.wifiLock = wifi == null ? null : wifi.createWifiLock(
                Build.VERSION.SDK_INT >= 29
                        ? WifiManager.WIFI_MODE_FULL_LOW_LATENCY
                        : WifiManager.WIFI_MODE_FULL_HIGH_PERF, "esp_robot_capture");
        if (this.wifiLock != null) {
            this.wifiLock.setReferenceCounted(true);
            this.wifiLock.acquire();
        }
        PowerManager pm = (PowerManager) context.getSystemService(Context.POWER_SERVICE);
        this.wakeLock = pm == null ? null : pm.newWakeLock(
                PowerManager.PARTIAL_WAKE_LOCK, "esp_robot_capture:discovery");
        if (this.wakeLock != null) {
            this.wakeLock.setReferenceCounted(true);
            this.wakeLock.acquire();
        }
        DatagramSocket s = null;
        try {
            s = new DatagramSocket(null);
            s.setReuseAddress(true);
            s.bind(new InetSocketAddress(PORT));
            s.setSoTimeout(500);
        } catch (Exception e) {
            Log.w(TAG, "bind discovery port", e);
            if (s != null) {
                s.close();
            }
        }
        this.socket = s;
        if (this.socket != null) {
            new Thread(this::listenLoop, "bcapture-discovery-rx").start();
            timer = new Timer("bcapture-discovery-tx", true);
            timer.scheduleAtFixedRate(new TimerTask() {
                @Override public void run() { sendProbe(); }
            }, 0, INTERVAL_MS);
        }
    }

    private void sendProbe() {
        if (socket == null || !running) {
            return;
        }
        try {
            JSONObject o = new JSONObject();
            o.put("type", "bcapture_probe");
            o.put("schema", CaptureProtocol.SCHEMA);
            o.put("app", "esp_robot_capture");
            o.put("phone", Build.MODEL);
            o.put("android", Build.VERSION.RELEASE);
            byte[] data = o.toString().getBytes(StandardCharsets.UTF_8);
            socket.send(new DatagramPacket(data, data.length,
                    InetAddress.getByName(GROUP), PORT));
        } catch (Exception e) {
            Log.w(TAG, "send probe", e);
        }
    }

    private void listenLoop() {
        byte[] buf = new byte[2048];
        while (running) {
            DatagramPacket pkt = new DatagramPacket(buf, buf.length);
            try {
                socket.receive(pkt);
            } catch (java.net.SocketTimeoutException ignored) {
                continue;
            } catch (Exception e) {
                if (running) {
                    Log.w(TAG, "listen", e);
                }
                break;
            }
            try {
                JSONObject o = new JSONObject(new String(pkt.getData(), pkt.getOffset(),
                        pkt.getLength(), StandardCharsets.UTF_8));
                if (!"bcapture_offer".equals(o.optString("type"))
                        || !CaptureProtocol.SCHEMA.equals(o.optString("schema"))) {
                    continue;
                }
                String host = o.optString("host", "");
                int port = o.optInt("port", 0);
                if (host.isEmpty() || port <= 0) {
                    continue;
                }
                String key = host + ":" + port;
                if (!key.equals(lastOffer)) {
                    lastOffer = key;
                    listener.onOffer(host, port);
                }
            } catch (Exception ignored) {
                // 非本服务的多播/单播包忽略
            }
        }
    }

    void close() {
        running = false;
        if (timer != null) {
            timer.cancel();
            timer = null;
        }
        if (socket != null) {
            socket.close();
        }
        if (lock != null && lock.isHeld()) {
            lock.release();
        }
        if (wifiLock != null && wifiLock.isHeld()) {
            wifiLock.release();
        }
        if (wakeLock != null && wakeLock.isHeld()) {
            wakeLock.release();
        }
    }
}
