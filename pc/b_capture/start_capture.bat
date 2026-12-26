@echo off
setlocal
set ROOT=%~dp0..\..
if "%~1"=="" (
  for /f "tokens=2 delims==" %%I in ('wmic os get localdatetime /value') do set DT=%%I
  set SESSION=%ROOT%\.workbuddy\tmp\b_sessions\b-%DT:~0,8%-%DT:~8,6%
) else (
  set SESSION=%~1
  shift
)
echo === Goose Capture PC 接收端 ===
echo 会话目录: %SESSION%
echo 手机 App 会经 239.255.42.99:4212 自报并自动填入 PC 地址。
echo 手填兜底地址（本机局域网 IP）:
python -c "import socket; s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM); s.connect(('8.8.8.8',80)); print(' ',s.getsockname()[0])" 2>nul || echo  （无法自动获取，请 ipconfig 查看）
echo.
python "%~dp0receiver.py" --out "%SESSION%" --tum %*
endlocal
