@echo off
setlocal
set ROOT=%~dp0..\..
if "%~1"=="" (
  for /f "tokens=2 delims==" %%I in ('wmic os get localdatetime /value') do set DT=%%I
  set SESSION=%ROOT%\.workbuddy\tmp\b_sessions\b-%DT:~0,8%-%DT:~8,6%
) else (
  set SESSION=%~1
)
echo === Goose Capture PC 接收端 ===
echo 会话目录: %SESSION%
echo 本机局域网地址（填入手机 PC IP 栏）:
python -c "import socket; s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM); s.connect(('8.8.8.8',80)); print(' ',s.getsockname()[0])"
echo.
python "%~dp0receiver.py" --out "%SESSION%" --tum %*
endlocal
