# Robot mobil autonom cu LiDAR, Raspberry Pi și Arduino

Acest proiect implementează un robot mobil autonom capabil să detecteze obstacole folosind un senzor LiDAR Scanse Sweep și să controleze deplasarea prin intermediul unei plăci Arduino Nano. Raspberry Pi rulează programul principal în Python, prelucrează datele LiDAR și trimite comenzi seriale către Arduino. Arduino controlează driverul de motoare L298N și execută comenzile de mișcare: înainte, stânga, dreapta și stop.

Proiectul se găsește pe următorul [link][https://github.com/bianca-floriana/Robot_Mobil_Autonom_Diploma].

## 1. Componente hardware utilizate

Componentele principale ale proiectului sunt:

* Raspberry Pi 3 Model B
* LiDAR Scanse Sweep
* Arduino Nano
* Driver de motoare L298N
* Două motoare DC
* Convertor buck pentru alimentare
* Baterie / sursă de alimentare
* Conexiuni USB între Raspberry Pi, LiDAR și Arduino

Raspberry Pi este responsabil de citirea datelor de la LiDAR și de luarea deciziilor de navigare, iar Arduino este responsabil de controlul motoarelor prin intermediul driverului L298N.

## 2. Structura proiectului

Fișierele principale ale proiectului sunt:

```text
/home/bianca/masinuta/
├── robot_lidar_stop.py
└── start_robot.sh
```

Fișierul `robot_lidar_stop.py` reprezintă codul principal al aplicației. Acesta citește datele de la LiDAR, calculează distanțele în sectoarele stânga, față și dreapta, decide direcția de deplasare și trimite comenzi către Arduino.

Fișierul `start_robot.sh` este scriptul de pornire. Acesta setează porturile seriale pentru LiDAR și Arduino, așteaptă inițializarea dispozitivelor USB și lansează programul Python cu parametrii necesari.

Fișierul de serviciu `robot-lidar.service` permite pornirea automată a robotului la pornirea Raspberry Pi-ului.

## 3. Instalarea pachetelor necesare

Pentru instalarea pachetelor de bază, se rulează:

```bash
sudo apt update
sudo apt install -y python3 python3-pip python3-serial git build-essential cmake
```

Pentru comunicarea serială cu Arduino se folosește biblioteca `pyserial`:

```bash
python3 -m pip install --user pyserial
```

Pentru comunicarea cu LiDAR-ul Scanse Sweep se folosește biblioteca `sweeppy`:

```bash
python3 -m pip install --user sweeppy
```

Dacă pachetul `sweeppy` nu funcționează direct, trebuie instalat SDK-ul pentru Scanse Sweep conform instrucțiunilor bibliotecii, apoi verificată instalarea cu:

```bash
python3 -c "from sweeppy import Sweep; print('sweeppy OK')"
```

Pentru accesul la porturile seriale, utilizatorul trebuie să fie în grupul `dialout`, "username" se inlocuieste cu numele utilizatorului:

```bash
sudo usermod -aG dialout username
sudo reboot
```

După repornire, se verifică grupurile utilizatorului:

```bash
groups
```

În listă trebuie să apară `dialout`.

## 4. Conectarea prin SSH

Pentru accesarea Raspberry Pi-ului de la laptop prin SSH, serviciul SSH trebuie activat:

```bash
sudo systemctl enable ssh
sudo systemctl start ssh
```

Adresa IP a Raspberry Pi-ului se poate afla cu:

```bash
hostname -I
```

De pe laptop, conectarea se face cu:

```bash
ssh username@ADRESA_IP
```

Exemplu:

```bash
ssh username@192.168.1.25
```


## 5. Verificarea porturilor seriale

LiDAR-ul și Arduino sunt detectate de Raspberry Pi ca dispozitive seriale, de forma `/dev/ttyUSB0`, `/dev/ttyUSB1` sau `/dev/ttyACM0`.

Pentru verificarea porturilor se folosește:

```bash
ls -l /dev/ttyUSB* /dev/ttyACM* 2>/dev/null
```

Pentru afișarea mesajelor de conectare USB se folosește:

```bash
dmesg | grep -E "ttyUSB|ttyACM|ch341|usb" | tail -40
```

În funcție de ordinea conectării, porturile se pot schimba. De exemplu:

```text
/dev/ttyUSB0 = Arduino
/dev/ttyUSB1 = LiDAR
```

sau invers:

```text
/dev/ttyUSB0 = LiDAR
/dev/ttyUSB1 = Arduino
```

De aceea, în scriptul `start_robot.sh` trebuie setate corect variabilele:

```bash
LIDAR="/dev/ttyUSB1"
ARDUINO="/dev/ttyUSB0"
```

sau, dacă porturile sunt inversate:

```bash
LIDAR="/dev/ttyUSB0"
ARDUINO="/dev/ttyUSB1"
```

## 6. Verificarea și compilarea codului Python

Codul Python nu necesită compilare în sens clasic, dar se poate verifica sintaxa înainte de rulare cu:

```bash
python3 -m py_compile /home/username/masinuta/robot_lidar_stop.py
```

Dacă această comandă nu afișează nicio eroare, fișierul Python este valid din punct de vedere sintactic.

Pentru verificarea scriptului Bash de pornire se folosește:

```bash
bash -n /home/username/masinuta/start_robot.sh
```

Dacă nu apare nicio eroare, scriptul este valid.

Scriptul trebuie să aibă drept de execuție:

```bash
chmod +x /home/username/masinuta/start_robot.sh
```

## 7. Compilarea și încărcarea codului pe Arduino

Codul pentru Arduino se compilează și se încarcă folosind Arduino IDE. Se selectează placa:

```text
Arduino Nano
```

și portul corespunzător plăcii Arduino.

Programul de pe Arduino trebuie să primească prin serial comenzile trimise de Raspberry Pi:

```text
FWD
LEFT
RIGHT
STOP
```

După încărcarea codului pe Arduino, se poate testa comunicarea serială direct din Raspberry Pi cu un script Python simplu care trimite comenzi către Arduino.

Exemplu de test:

```bash
python3 - <<'EOF'
import serial
import time

arduino = serial.Serial('/dev/ttyUSB0', 115200, timeout=0.2)
time.sleep(2)

for cmd in ["STOP", "FWD", "STOP", "LEFT", "STOP", "RIGHT", "STOP"]:
    print("Trimit:", cmd)
    arduino.write((cmd + "\n").encode())
    arduino.flush()
    time.sleep(1)

arduino.close()
EOF
```

Portul `/dev/ttyUSB0` se modifică în funcție de portul real al plăcii Arduino.

## 8. Testarea LiDAR-ului

Pentru calibrarea LiDAR-ului se folosește opțiunea `--calibrate`:

```bash
cd /home/username/masinuta
python3 -u robot_lidar_stop.py --lidar /dev/ttyUSB1 --calibrate
```

În timpul calibrării, se plasează un obiect la 20–30 cm în fața robotului și se observă unghiul afișat. Acest unghi se folosește apoi pentru parametrul `--front`.

Exemplu:

```text
Cel mai apropiat obiect: unghi=275.0 grade, distanta=25 cm
```

În acest caz, direcția frontală a robotului este:

```bash
--front 275
```

## 9. Lansarea manuală a aplicației

Pentru pornirea manuală a robotului, se rulează:

```bash
cd /home/username/masinuta
./start_robot.sh
```

Scriptul `start_robot.sh` lansează programul principal cu parametrii configurați, de exemplu:

```bash
/usr/bin/python3 -u /home/username/masinuta/robot_lidar_stop.py \
  --lidar "$LIDAR" \
  --arduino "$ARDUINO" \
  --front 275 \
  --front-width 80 \
  --side-width 80 \
  --side-angle 75 \
  --speed 55 \
  --stop 45 \
  --resume 45 \
  --clear 30 \
  --min-escape 30 \
  --turn-time 0.20 \
  --side-time 0.20 \
  --avoid-step-time 0.10 \
  --lidar-open-timeout 8 \
  --max-lidar-errors 3 \
  --lidar-retry-delay 3 \
  --max-empty-scans 30 \
  --start-delay 10
```

Programul citește LiDAR-ul, calculează distanțele din stânga, față și dreapta, apoi trimite comenzi către Arduino pentru deplasare.

Pentru oprirea manuală a programului se folosește:

```text
Ctrl + C
```

La oprire, programul trimite comanda `STOP` către Arduino pentru siguranță.

## 10. Configurarea serviciului systemd

Pentru pornirea automată a robotului la boot se folosește serviciul:

```text
robot-lidar.service
```

Fișierul serviciului se află la:

```bash
/etc/systemd/system/robot-lidar.service
```


După crearea sau modificarea fișierului, se reîncarcă serviciile `systemd`:

```bash
sudo systemctl daemon-reload
```

## 11. Pornirea serviciului

Pentru pornirea serviciului:

```bash
sudo systemctl start robot-lidar.service
```

Pentru activarea pornirii automate la boot:

```bash
sudo systemctl enable robot-lidar.service
```

Pentru verificarea stării serviciului:

```bash
sudo systemctl status robot-lidar.service --no-pager
```

Dacă serviciul rulează corect, statusul trebuie să fie:

```text
active (running)
```

## 12. Oprirea serviciului

Pentru oprirea serviciului:

```bash
sudo systemctl stop robot-lidar.service
```

Pentru dezactivarea pornirii automate la boot:

```bash
sudo systemctl disable robot-lidar.service
```

Pentru oprire și dezactivare completă:

```bash
sudo systemctl stop robot-lidar.service
sudo systemctl disable robot-lidar.service
```

Dacă serviciul apare cu status `failed`, starea poate fi curățată cu:

```bash
sudo systemctl reset-failed robot-lidar.service
```

Apoi se verifică:

```bash
sudo systemctl status robot-lidar.service --no-pager
```

## 13. Vizualizarea logurilor

Logurile serviciului se pot urmări în timp real cu:

```bash
sudo journalctl -u robot-lidar.service -f
```


Pentru afișarea logurilor de la ultima pornire a sistemului:

```bash
sudo journalctl -u robot-lidar.service -b --no-pager
```


## 14. Testarea manuală înainte de pornirea serviciului

Înainte de pornirea serviciului automat, este recomandată testarea manuală a componentelor.

Test LiDAR:

```bash
cd /home/username/masinuta
python3 -u robot_lidar_stop.py --lidar /dev/ttyUSB1 --calibrate
```

Test Arduino:

```bash
python3 - <<'EOF'
import serial
import time

arduino = serial.Serial('/dev/ttyUSB0', 115200, timeout=0.2)
time.sleep(2)

for cmd in ["STOP", "FWD", "STOP", "LEFT", "STOP", "RIGHT", "STOP"]:
    print("Trimit:", cmd)
    arduino.write((cmd + "\n").encode())
    arduino.flush()
    time.sleep(1)

arduino.close()
EOF
```

Test aplicație completă:

```bash
cd /home/username/masinuta
./start_robot.sh
```

Abia după ce testele manuale funcționează corect se recomandă pornirea serviciului `systemd`.

## 15. Probleme frecvente

Dacă programul se blochează la deschiderea LiDAR-ului, se verifică portul corect și se resetează dispozitivul USB:

```bash
sudo pkill -9 -f robot_lidar_stop.py
sudo fuser -k /dev/ttyUSB0 2>/dev/null
sudo fuser -k /dev/ttyUSB1 2>/dev/null
```

Apoi se scoate și se reconectează LiDAR-ul.

Dacă apare eroarea:

```text
RuntimeError('invalid scan response commands')
```

aceasta indică o problemă de comunicare cu LiDAR-ul. Programul trebuie să oprească robotul, să închidă conexiunea și să reîncerce.

Dacă apare:

```text
free(): invalid pointer
```

problema este produsă de biblioteca nativă `sweeppy/libsweep`, de obicei atunci când conexiunea LiDAR este închisă incorect sau de mai multe ori. În acest caz, programul trebuie modificat astfel încât conexiunea LiDAR să fie închisă o singură dată.

Dacă serviciul rămâne în starea `failed`, se folosește:

```bash
sudo systemctl reset-failed robot-lidar.service
```

Dacă Raspberry Pi nu vede porturile USB, se verifică:

```bash
ls -l /dev/ttyUSB* /dev/ttyACM* 2>/dev/null
dmesg | grep -E "ttyUSB|ch341|usb" | tail -40
```

## 16. Recomandări de utilizare

Este recomandat ca Raspberry Pi să fie alimentat de la o sursă stabilă, separată de alimentarea motoarelor. Motoarele pot produce variații de tensiune care pot afecta funcționarea Raspberry Pi-ului și comunicarea USB cu LiDAR-ul.

De asemenea, este recomandat ca testele să fie făcute treptat:

```text
1. Raspberry Pi fără periferice
2. Raspberry Pi + LiDAR
3. Raspberry Pi + Arduino
4. Raspberry Pi + LiDAR + Arduino
5. Test manual al programului
6. Pornire prin serviciu systemd
```

Această ordine ajută la identificarea rapidă a problemelor hardware, de alimentare sau de comunicare serială.
