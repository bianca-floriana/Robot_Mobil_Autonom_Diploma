#!/bin/bash

cd /home/bianca/masinuta

LIDAR="/dev/ttyUSB0"
ARDUINO="/dev/ttyUSB1"

echo "Astept LiDAR si Arduino..."

for i in {1..60}; do
  if [ -e "$LIDAR" ] && [ -e "$ARDUINO" ]; then
    echo "LiDAR gasit:   $LIDAR"
    echo "Arduino gasit: $ARDUINO"
    break
  fi

  echo "Inca astept USB... $i"
  sleep 1
done

if [ ! -e "$LIDAR" ]; then
  echo "Eroare: LiDAR-ul nu a aparut pe $LIDAR"
  echo "Porturi disponibile:"
  ls -l /dev/ttyUSB* /dev/ttyACM* 2>/dev/null
  exit 1
fi

if [ ! -e "$ARDUINO" ]; then
  echo "Eroare: Arduino nu a aparut pe $ARDUINO"
  echo "Porturi disponibile:"
  ls -l /dev/ttyUSB* /dev/ttyACM* 2>/dev/null
  exit 1
fi

echo "USB-urile au aparut."
echo "Astept 15 secunde ca LiDAR-ul sa fie complet pregatit..."
sleep 15

echo "Pornesc robotul cu navigare pe sectoare: STANGA / FATA / DREAPTA..."

LOG_FILE="/tmp/robot_lidar_runtime.log"
WATCHDOG=45

echo "Pornesc Python cu watchdog pentru LiDAR..."
: > "$LOG_FILE"

CMD=(
  /usr/bin/python3 -u /home/bianca/masinuta/robot_lidar_stop.py
  --lidar "$LIDAR"
  --arduino "$ARDUINO"
  --front 275
  --front-width 80
  --side-width 80
  --side-angle 75
  --speed 55
  --stop 40
  --resume 45
  --clear 30
  --min-escape 30
  --turn-time 0.60
  --side-time 0.30
  --back-time 0.60
  --avoid-step-time 0.10
  --lidar-open-timeout 8
  --max-lidar-errors 3
  --lidar-retry-delay 3
  --max-empty-scans 30
  --start-delay 10
)

"${CMD[@]}" >> "$LOG_FILE" 2>&1 &
PY_PID=$!

tail -f "$LOG_FILE" &
TAIL_PID=$!

cleanup() {
  echo "Oprire start_robot.sh. Opresc Python..."

  if kill -0 "$PY_PID" 2>/dev/null; then
    kill -INT "$PY_PID" 2>/dev/null
    sleep 3

    if kill -0 "$PY_PID" 2>/dev/null; then
      echo "Python este blocat. Trimit SIGKILL."
      kill -KILL "$PY_PID" 2>/dev/null
    fi
  fi

  if kill -0 "$TAIL_PID" 2>/dev/null; then
    kill "$TAIL_PID" 2>/dev/null
  fi
}

trap cleanup INT TERM

echo "Astept confirmarea: LiDAR deschis cu succes"
echo "Watchdog: $WATCHDOG secunde"

OPENED=0

for i in $(seq 1 "$WATCHDOG"); do
  if grep -q "LiDAR deschis cu succes" "$LOG_FILE"; then
    echo "LiDAR-ul s-a deschis corect."
    OPENED=1
    break
  fi

  if ! kill -0 "$PY_PID" 2>/dev/null; then
    echo "Python s-a oprit inainte ca LiDAR-ul sa se deschida."
    wait "$PY_PID"
    STATUS=$?

    if kill -0 "$TAIL_PID" 2>/dev/null; then
      kill "$TAIL_PID" 2>/dev/null
    fi

    exit "$STATUS"
  fi

  sleep 1
done

if [ "$OPENED" -ne 1 ]; then
  echo "EROARE: LiDAR-ul nu s-a deschis in $WATCHDOG secunde."
  echo "Opresc fortat procesul Python."

  cleanup

  echo "Ultimele 40 de linii din log:"
  tail -n 40 "$LOG_FILE"

  exit 2
fi

wait "$PY_PID"
STATUS=$?

if kill -0 "$TAIL_PID" 2>/dev/null; then
  kill "$TAIL_PID" 2>/dev/null
fi

exit "$STATUS"