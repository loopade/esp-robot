@echo off
setlocal
set ROOT=%~dp0..\..
set APK=%ROOT%\android_capture\app\build\outputs\apk\debug\app-debug.apk
set ADB=%ROOT%\android_capture\platform-tools\adb.exe
if not exist "%ADB%" set ADB=%ROOT%\.workbuddy\tmp\b-prep\toolchain\android-sdk\platform-tools\adb.exe
if not exist "%APK%" (
  echo 未找到 APK: %APK%
  echo 请先构建: cd android_capture ^&^& gradlew assembleDebug
  exit /b 1
)
if not "%~1"=="" (
  echo 连接无线 adb: %~1
  "%ADB%" connect "%~1"
)
"%ADB%" devices
"%ADB%" install -r "%APK%"
endlocal
