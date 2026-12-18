# Pi Radar

Portable people-tracking radar on a Raspberry Pi 3A+ with an HLK-LD2450 24GHz mmWave sensor.
The phone is the display (web UI served over WiFi); people show as anonymous red dots.

## One-time setup on the Pi
```
git clone https://github.com/Duckyspace/piradar.git ~/piradar
bash ~/piradar/setup.sh
```

## Updating
Claude pushes new code here. On the phone radar page, tap the **update** button —
the Pi runs `git pull` and restarts itself. No file copying.

Run manually (demo, no sensor): `python3 radar_web.py --demo`
