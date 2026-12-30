@echo off
chcp 65001 >nul
rem 接收 ZedBoard UART 傳來的 OLED 畫面並顯示（用法: run_view.bat [COM埠] [baud]）
py -3 "%~dp0pc_view.py" %*
pause
