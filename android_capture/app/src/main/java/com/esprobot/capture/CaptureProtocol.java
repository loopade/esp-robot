package com.esprobot.capture;

import org.json.JSONException;
import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.util.zip.CRC32;

/** 无线帧传输协议 esp_bcapture_v1，细节见 pc/b_capture/README.md。 */
final class CaptureProtocol {
    static final String SCHEMA = "esp_bcapture_v1";
    static final byte[] MAGIC = {'E', 'S', 'P', 'B'};

    private CaptureProtocol() {}

    static byte[] frame(JSONObject header, byte[] payload) throws IOException, JSONException {
        header.put("payload_len", payload.length);
        byte[] head = header.toString().getBytes(StandardCharsets.UTF_8);
        ByteArrayOutputStream out = new ByteArrayOutputStream(head.length + payload.length + 12);
        out.write(MAGIC);
        out.write(intToBytes(head.length));
        out.write(head);
        out.write(payload);
        CRC32 crc = new CRC32();
        crc.update(head);
        crc.update(payload);
        out.write(intToBytes((int) crc.getValue()));
        return out.toByteArray();
    }

    static JSONObject header(String kind, String sessionId, int generation, long seq,
                             long capturedAtNs, long wallClockMs) throws JSONException {
        JSONObject o = new JSONObject();
        o.put("schema", SCHEMA);
        o.put("kind", kind);
        o.put("session_id", sessionId);
        o.put("generation", generation);
        o.put("seq", seq);
        // 采集时刻使用 Android 单调时钟，RGB 与深度同域可比；墙钟仅用于跨设备参考。
        o.put("captured_at_ns", capturedAtNs);
        o.put("wall_clock_ms", wallClockMs);
        return o;
    }

    private static byte[] intToBytes(int v) {
        return ByteBuffer.allocate(4).order(ByteOrder.BIG_ENDIAN).putInt(v).array();
    }
}
