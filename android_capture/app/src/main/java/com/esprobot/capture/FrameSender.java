package com.esprobot.capture;

import android.os.SystemClock;
import android.util.Log;

import org.json.JSONException;
import org.json.JSONObject;

import java.io.IOException;
import java.io.OutputStream;
import java.net.InetSocketAddress;
import java.net.Socket;
import java.util.Map;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.concurrent.BlockingQueue;
import java.util.concurrent.ConcurrentHashMap;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicLong;
import java.util.concurrent.atomic.AtomicReference;

/** 单 TCP 连接发送帧；队列有界，满时丢最旧帧，避免积压和延迟无界增长。 */
final class FrameSender {
    private static final String TAG = "FrameSender";
    private static final int QUEUE_CAPACITY = 24;

    private final String host;
    private final int port;
    private final String sessionId;
    private final BlockingQueue<byte[]> queue = new ArrayBlockingQueue<>(QUEUE_CAPACITY);
    private final ExecutorService worker = Executors.newSingleThreadExecutor();
    private final Map<String, AtomicLong> seqByKind = new ConcurrentHashMap<>();
    private final AtomicInteger generation = new AtomicInteger(1);
    private final AtomicLong dropped = new AtomicLong();
    private final AtomicReference<String> status = new AtomicReference<>("idle");
    private final AtomicReference<JSONObject> deviceInfo = new AtomicReference<>();
    private volatile boolean running = true;

    FrameSender(String host, int port, String sessionId) {
        this.host = host;
        this.port = port;
        this.sessionId = sessionId;
        worker.execute(this::loop);
    }

    void nextGeneration() {
        generation.incrementAndGet();
        seqByKind.clear();
    }

    int generation() {
        return generation.get();
    }

    long dropped() {
        return dropped.get();
    }

    String status() {
        return status.get();
    }

    void hello(JSONObject info) {
        deviceInfo.set(info);
        try {
            JSONObject h = header("hello");
            h.put("device", info);
            publish(h, new byte[0]);
        } catch (JSONException e) {
            Log.w(TAG, "hello", e);
        }
    }

    void rgb(long capturedAtNs, long wallClockMs, int width, int height, int stride,
             byte[] jpeg, String depthMirror) {
        try {
            JSONObject h = header("rgb");
            h.put("captured_at_ns", capturedAtNs);
            h.put("wall_clock_ms", wallClockMs);
            h.put("camera", "astra_pro_plus_060F");
            h.put("calibration_id", "astra_pro_plus_060F");
            h.put("width", width);
            h.put("height", height);
            h.put("stride", stride);
            h.put("encoding", "jpeg");
            h.put("depth_mirror", depthMirror);
            publish(h, jpeg);
        } catch (JSONException e) {
            Log.w(TAG, "rgb header", e);
        }
    }

    void depth(long capturedAtNs, long wallClockMs, long deviceClockNs,
               int width, int height, int stride, byte[] zlibU16, String depthMirror) {
        try {
            JSONObject h = header("depth");
            h.put("captured_at_ns", capturedAtNs);
            h.put("wall_clock_ms", wallClockMs);
            h.put("device_clock_ns", deviceClockNs);
            h.put("camera", "astra_pro_plus_060F");
            h.put("calibration_id", "astra_pro_plus_060F");
            h.put("width", width);
            h.put("height", height);
            h.put("stride", stride);
            h.put("encoding", "u16le_zlib");
            h.put("depth_units", "mm");
            h.put("depth_mirror", depthMirror);
            publish(h, zlibU16);
        } catch (JSONException e) {
            Log.w(TAG, "depth header", e);
        }
    }

    void telemetry(JSONObject values) {
        try {
            JSONObject h = header("telemetry");
            h.put("captured_at_ns", SystemClock.elapsedRealtimeNanos());
            h.put("wall_clock_ms", System.currentTimeMillis());
            publish(h, values.toString().getBytes("UTF-8"));
        } catch (Exception e) {
            Log.w(TAG, "telemetry", e);
        }
    }

    void bye() {
        try {
            publish(header("bye"), new byte[0]);
        } catch (JSONException e) {
            Log.w(TAG, "bye", e);
        }
    }

    void close() {
        running = false;
        bye();
        worker.shutdownNow();
    }

    private JSONObject header(String kind) throws JSONException {
        return CaptureProtocol.header(kind, sessionId, generation.get(),
                seqByKind.computeIfAbsent(kind, k -> new AtomicLong()).incrementAndGet(),
                SystemClock.elapsedRealtimeNanos(), System.currentTimeMillis());
    }

    private void publish(JSONObject h, byte[] payload) {
        try {
            byte[] wire = CaptureProtocol.frame(h, payload);
            if (!queue.offer(wire)) {
                queue.poll();
                dropped.incrementAndGet();
                queue.offer(wire);
            }
        } catch (IOException | JSONException e) {
            Log.w(TAG, "encode frame", e);
        }
    }

    private void loop() {
        while (running) {
            try {
                byte[] wire = queue.poll(500, TimeUnit.MILLISECONDS);
                if (wire == null) {
                    continue;
                }
                try (Socket socket = new Socket()) {
                    socket.connect(new InetSocketAddress(host, port), 3000);
                    socket.setTcpNoDelay(true);
                    status.set("connected " + host + ":" + port);
                    OutputStream out = socket.getOutputStream();
                    JSONObject info = deviceInfo.get();
                    if (info != null) {
                        try {
                            JSONObject h = new JSONObject();
                            h.put("schema", CaptureProtocol.SCHEMA);
                            h.put("kind", "hello");
                            h.put("session_id", sessionId);
                            h.put("generation", generation.get());
                            h.put("seq", 0);
                            h.put("captured_at_ns", SystemClock.elapsedRealtimeNanos());
                            h.put("wall_clock_ms", System.currentTimeMillis());
                            h.put("device", info);
                            out.write(CaptureProtocol.frame(h, new byte[0]));
                        } catch (JSONException e) {
                            Log.w(TAG, "reconnect hello", e);
                        }
                    }
                    // 先发当前帧，再消费后续帧；断线时队首帧丢弃后重连。
                    out.write(wire);
                    while (running) {
                        byte[] next = queue.poll(1000, TimeUnit.MILLISECONDS);
                        if (next == null) {
                            // 保活探测：写不出去会抛异常触发重连。
                            out.flush();
                            continue;
                        }
                        out.write(next);
                    }
                } catch (IOException e) {
                    status.set("reconnecting: " + e.getMessage());
                    queue.poll(); // 丢弃断线期间积压的旧帧
                    try {
                        Thread.sleep(1000);
                    } catch (InterruptedException ignored) {
                        Thread.currentThread().interrupt();
                    }
                }
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                break;
            }
        }
        status.set("stopped");
    }
}
