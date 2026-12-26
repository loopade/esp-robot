@echo off
setlocal
set ROOT=%~dp0..\..
set APK=%ROOT%\android_capture\app\build\outputs\apk\debug\app-debug.apk
set ADB=%ROOT%\.workbuddy\tmp\b-prep\toolchain\android-sdk\platform-tools\adb.exe
if not exist "%ADB%" set ADB=%ROOT%\android_capture\platform-tools\adb.exe
if not exist "%APK%" (
  echo 未找到 APK: %APK%
  echo 请先构建: cd android_capture ^&^& gradlew assembleDebug
  exit /b 1
)
echo 本脚本仅用于安装 APK；采集运行期不依赖 adb，手机 App 会多播自报发现 PC。
if not "%~1"=="" (
  echo 连接无线 adb: %~1
  "%ADB%" connect "%~1"
)
"%ADB%" devices
"%ADB%" install -r "%APK%"
if errorlevel 1 echo 若无线 adb 未授权，请先用 USB 连接手机执行一次，或使用 install_apk.bat ^<手机IP^>:5555
endlocal
