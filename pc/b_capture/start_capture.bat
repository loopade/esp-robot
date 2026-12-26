@echo off
setlocal
set ROOT=%~dp0..\..
if "%~1"=="" (
  for /f "delims=" %%I in ('python -c "import datetime;print(datetime.datetime.now().strftime('b-%%Y%%m%%d-%%H%%M%%S'))"') do set SESSION=%ROOT%\.workbuddy\tmp\b_sessions\%%I
) else (
  set SESSION=%~1
  shift
)
echo === Goose Capture PC Receiver ===
echo Session dir: %SESSION%
echo Phone app discovers PC via 239.255.42.99:4212 automatically.
echo Fallback manual PC IP:
python -c "import socket; s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM); s.connect(('8.8.8.8',80)); print(' ',s.getsockname()[0])" 2>nul || echo  (unavailable, check ipconfig)
echo.
python "%~dp0receiver.py" --out "%SESSION%" --tum %*
endlocal
