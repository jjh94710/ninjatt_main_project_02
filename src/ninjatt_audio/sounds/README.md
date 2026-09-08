# 효과음 파일

`<키>.wav` 이름으로 넣으면 TTS 대신 이 파일이 재생된다.
필요한 키: patrol_start, patrol_done, inspect_ok, inspect_displaced,
inspect_missing, inspect_blocked, inspect_uncertain, alert_abnormal,
recheck_start, nav_failed, cancelled

형식은 16 kHz mono wav 권장:
    ffmpeg -i in.mp3 -ar 16000 -ac 1 alert_abnormal.wav
