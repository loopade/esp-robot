#!/usr/bin/env bash
# 从 Orbbec OpenNI 2.3.0.85 Android SDK 复制厂商库与 OpenNI 配置。
# 厂商二进制不纳入 Git；构建前执行一次。
#
# 默认读取已解压的 SDK 目录（环境变量 ORBBEC_ANDROID_SDK），
# 或传压缩包路径作为第一个参数。
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
APP="$ROOT/app"
SDK_ROOT="${1:-${ORBBEC_ANDROID_SDK:-}}"
if [ -z "$SDK_ROOT" ]; then
  echo "用法: ORBBEC_ANDROID_SDK=<解压后的 OpenNI Android SDK 目录> $0" >&2
  echo "或:   $0 <openni_android.zip>" >&2
  exit 2
fi

if [ -f "$SDK_ROOT" ]; then
  TMP="$(mktemp -d)"
  unzip -q -o "$SDK_ROOT" -d "$TMP"
  SDK_ROOT="$(find "$TMP" -maxdepth 1 -type d -name 'OpenNI_*' | head -1)"
fi

SRC="$SDK_ROOT/samples/Samples-android/app"
if [ ! -f "$SRC/libs/openni2.3.jar" ]; then
  echo "找不到厂商库: $SRC/libs/openni2.3.jar" >&2
  exit 1
fi

mkdir -p "$APP/libs/arm64-v8a" "$APP/libs/armeabi-v7a" "$APP/src/main/assets/openni"
# UVC 彩色流使用 Maven Central 的 org.uvccamera:lib:0.0.13（已修复 Android 13+ 广播注册），
# 不再复制 Orbbec SDK 自带旧版 libuvc2-release.aar。
cp "$SRC/libs/openni2.3.jar" "$APP/libs/"
for ABI in arm64-v8a armeabi-v7a; do
  for LIB in libIRUtils.so libOniFile.so libOpenNI2.jni.so libOpenNI2.so liborbbec.so liborbbecusb2.so; do
    cp "$SRC/libs/$ABI/$LIB" "$APP/libs/$ABI/"
  done
done
cp "$SRC/src/main/assets/openni/OpenNI.ini" "$APP/src/main/assets/openni/"

# 修补深度输出格式与分辨率（兼容 CRLF）：
# OutputFormat 100 = 1 mm 整数深度；Resolution 1 = VGA 640x480。
python - "$SRC/src/main/assets/openni/orbbec.ini" "$APP/src/main/assets/openni/orbbec.ini" <<'PY'
import re, sys
src, dst = sys.argv[1], sys.argv[2]
with open(src, 'r', encoding='utf-8', newline='') as f:
    text = f.read()
text, n1 = re.subn(r'(?m)^(OutputFormat=)102\s*$', r'\g<1>100', text)
text, n2 = re.subn(r'(?m)^(Resolution=)17\s*$', r'\g<1>1', text)
assert n1 == 1 and n2 == 1, f'orbbec.ini 修补失败: OutputFormat={n1}, Resolution={n2}'
with open(dst, 'w', encoding='utf-8', newline='') as f:
    f.write(text)
print('orbbec.ini: OutputFormat=100, Resolution=1')
PY

if [ -n "${ANDROID_HOME:-}" ] && [ ! -f "$ROOT/local.properties" ]; then
  printf 'sdk.dir=%s\n' "$ANDROID_HOME" | sed 's/\\/\\\\/g' > "$ROOT/local.properties"
fi
echo "厂商库就绪: $APP/libs"
