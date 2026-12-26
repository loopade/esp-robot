@echo off
setlocal
set ROOT=%~dp0..\..
set APK=%ROOT%\android_capture\app\build\outputs\apk\debug\app-debug.apk
set ADB=
where adb >nul 2>nul
if not errorlevel 1 set ADB=adb
if not defined ADB (
  for %%P in ("A:\Android\SDK\platform-tools\adb.exe" "%ROOT%\.workbuddy\tmp\b-prep\toolchain\android-sdk\platform-tools\adb.exe" "%ROOT%\android_capture\platform-tools\adb.exe") do (
    if not defined ADB if exist %%~P set ADB=%%~P
  )
)
if not defined ADB (
  echo adb not found. Add Android SDK platform-tools to PATH.
  exit /b 1
)
if not exist "%APK%" (
  echo APK not found: %APK%
  echo Build first: cd android_capture ^&^& gradlew assembleDebug
  exit /b 1
)
echo Using adb: %ADB%
echo Install only; capture runtime does not use adb ^(phone discovers PC via multicast^).
if not "%~1"=="" (
  echo Connecting wireless adb: %~1
  "%ADB%" connect "%~1"
)
"%ADB%" devices
"%ADB%" install -r "%APK%"
if errorlevel 1 echo If wireless adb is unauthorized, connect via USB once or pass ^<phone-ip^>:5555
endlocal
