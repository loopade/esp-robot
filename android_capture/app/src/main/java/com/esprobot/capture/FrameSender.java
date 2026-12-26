package com.esprobot.capture;

import android.os.SystemClock;
import android.util.Log;

import org.json.JSONException;
import org.json.JSONObject;

import java.io.BufferedReader;
import java.io.IOException;
import java.io.InputStreamReader;
import java.io.OutputStream;
import java.net.InetSocketAddress;
import java.net.Socket;
import java.nio.charset.StandardCharsets;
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

/** 单 TCP 长连接：发 esp_bcapture_v1 帧，并接收 PC 下发的一行 JSON 命令。 */
final class FrameSender {
    private static final String TAG = "FrameSender";
    private static final int QUEUE_CAPACITY = 24;

    interface CommandListener {
        void onCommand(String cmd);
    }

    private final String host;
    private final int port;
    private final CommandListener listener;
    private final BlockingQueue<byte[]> queue = new ArrayBlockingQueue<>(QUEUE_CAPACITY);
    private final ExecutorService worker = Executors.newCachedThreadPool();
    private final Map<String, AtomicLong> seqByKind = new ConcurrentHashMap<>();
    private final AtomicInteger generation = new AtomicInteger(1);
    private final AtomicLong dropped = new AtomicLong();
    private final AtomicReference<String> status = new AtomicReference<>("idle");
    private final AtomicReference<JSONObject> deviceInfo = new AtomicReference<>();
    private final AtomicReference<String> sessionId = new AtomicReference<>();
    private volatile boolean running = true;
    private volatile Socket socket;

    FrameSender(String host, int port, String sessionId, CommandListener listener) {
        this.host = host;
        this.port = port;
        this.sessionId.set(sessionId);
        this.listener = listener;
        worker.execute(this::writeLoop);
    }

    /** 远程/本地每次开始采集时换新会话号，便于 PC 端分会话落盘。 */
    void resetSession(String id, JSONObject info) {
        sessionId.set(id);
        generation.set(1);
        seqByKind.clear();
        hello(info);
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
            publish(header("hello"), info.toString().getBytes("UTF-8"));
        } catch (Exception e) {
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
        Socket s = socket;
        if (s != null) {
            try { s.close(); } catch (IOException ignored) {}
        }
        worker.shutdownNow();
    }

    private JSONObject header(String kind) throws JSONException {
        return CaptureProtocol.header(kind, sessionId.get(), generation.get(),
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

    private void writeLoop() {
        while (running) {
            Socket current = null;
            try {
                current = new Socket();
                socket = current;
                current.connect(new InetSocketAddress(host, port), 3000);
                current.setTcpNoDelay(true);
                current.setKeepAlive(true);
                status.set("connected " + host + ":" + port);
                OutputStream out = current.getOutputStream();
                // 连接建立即发 hello，不等待出帧，这样 PC 网页可在采集未开始时远程下发 start。
                JSONObject info = deviceInfo.get();
                if (info != null) {
                    JSONObject h = new JSONObject();
                    h.put("schema", CaptureProtocol.SCHEMA);
                    h.put("kind", "hello");
                    h.put("session_id", sessionId.get());
                    h.put("generation", generation.get());
                    h.put("seq", 0);
                    h.put("captured_at_ns", SystemClock.elapsedRealtimeNanos());
                    h.put("wall_clock_ms", System.currentTimeMillis());
                    out.write(CaptureProtocol.frame(h, info.toString().getBytes("UTF-8")));
                }
                final Socket active = current;
                if (running) {
                    worker.execute(() -> readCommands(active));
                }
                while (running) {
                    byte[] next = queue.poll(500, TimeUnit.MILLISECONDS);
                    if (next == null) {
                        out.flush();
                        continue;
                    }
                    out.write(next);
                }
                return;
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                break;
            } catch (IOException | JSONException e) {
                if (!running) break;
                status.set("reconnecting: " + e.getMessage());
                queue.poll();
                try {
                    Thread.sleep(1000);
                } catch (InterruptedException ignored) {
                    Thread.currentThread().interrupt();
                    break;
                }
            } finally {
                if (current != null) {
                    try { current.close(); } catch (IOException ignored) {}
                }
            }
        }
        status.set("stopped");
    }

    /** PC -> 手机的命令为一行紧凑 JSON：{"cmd":"start"} 或 {"cmd":"stop"}。 */
    private void readCommands(Socket current) {
        try (BufferedReader reader = new BufferedReader(
                new InputStreamReader(current.getInputStream(), StandardCharsets.UTF_8))) {
            String line;
            while (running && !current.isClosed() && (line = reader.readLine()) != null) {
                if (line.isEmpty()) continue;
                try {
                    JSONObject cmd = new JSONObject(line);
                    String action = cmd.optString("cmd", "");
                    if (action.equals("start") || action.equals("stop")) {
                        listener.onCommand(action);
                    } else {
                        Log.w(TAG, "unknown command: " + action);
                    }
                } catch (JSONException e) {
                    Log.w(TAG, "bad command: " + line);
                }
            }
        } catch (IOException e) {
            if (running) Log.w(TAG, "command read", e);
        } finally {
            // 对端/读线程断开时主动关闭 socket，使 writeLoop 的下一次 flush 抛异常并进入重连。
            try { current.close(); } catch (IOException ignored) {}
        }
    }
}
