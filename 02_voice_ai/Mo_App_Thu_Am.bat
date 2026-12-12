@echo off
cd /d D:\Robot_6DOF_AI\02_voice_ai
"%USERPROFILE%\Documents\ChatGPT\Project Robot & AI\RTMDet_Wrist_384_Windows_Code\.runtime\venv\Scripts\python.exe" voice_recorder_app.py
if errorlevel 1 pause
