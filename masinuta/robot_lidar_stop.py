#!/usr/bin/env python3

import argparse
import time
import signal
import sys
import serial
from sweeppy import Sweep


running = True


def stop_program(sig, frame):
    """
    Handler pentru Ctrl+C / SIGINT.
    Ridicam KeyboardInterrupt ca programul sa poata iesi si cand este blocat
    intr-o operatie LiDAR.
    """
    global running
    running = False
    print("Oprire manuala cu Ctrl+C.", flush=True)
    raise KeyboardInterrupt


signal.signal(signal.SIGINT, stop_program)


def angle_diff_deg(angle, center):
    return (angle - center + 180) % 360 - 180


def sector_distance_cm(scan, center_deg, width_deg, min_signal):
    """
    Returneaza cea mai apropiata distanta dintr-un sector LiDAR.
    Daca nu exista date valide in sector, returneaza None.
    """
    distances = []

    for sample in scan.samples:
        angle_deg = (sample.angle / 1000.0) % 360.0
        distance_cm = int(sample.distance)
        signal_strength = int(sample.signal_strength)

        if distance_cm <= 1:
            continue

        if signal_strength < min_signal:
            continue

        if abs(angle_diff_deg(angle_deg, center_deg)) <= width_deg / 2:
            distances.append(distance_cm)

    if not distances:
        return None

    distances.sort()
    return distances[0]


def closest_object(scan, min_signal):
    best = None

    for sample in scan.samples:
        distance_cm = int(sample.distance)
        signal_strength = int(sample.signal_strength)

        if distance_cm <= 1:
            continue

        if signal_strength < min_signal:
            continue

        if best is None or distance_cm < int(best.distance):
            best = sample

    return best


def send_command(arduino, command, last_command=None, force=False):
    """
    Trimite comanda catre Arduino.
    Comenzile asteptate de Arduino:
    FWD, BACK, LEFT, RIGHT, STOP
    """
    if force or command != last_command:
        print(f"Comanda Arduino: {command}", flush=True)
        arduino.write((command + "\n").encode("utf-8"))
        arduino.flush()
        return command

    return last_command


class LidarOpenTimeout(Exception):
    pass


def handle_lidar_alarm(signum, frame):
    raise LidarOpenTimeout("Timeout la deschiderea LiDAR-ului.")


def open_sweep_with_timeout(lidar_port, timeout_seconds):
    """
    Deschide LiDAR-ul cu timeout.
    Daca Sweep.__enter__ ramane blocat, ridica exceptie.
    """
    old_handler = signal.signal(signal.SIGALRM, handle_lidar_alarm)
    signal.alarm(timeout_seconds)

    sweep = None

    try:
        sweep = Sweep(lidar_port)
        sweep.__enter__()
        return sweep

    except Exception:
        if sweep is not None:
            try:
                sweep.__exit__(None, None, None)
            except Exception:
                pass
        raise

    finally:
        signal.alarm(0)
        signal.signal(signal.SIGALRM, old_handler)


def format_distance(distance_cm):
    if distance_cm is None:
        return "None"
    return f"{distance_cm:.0f}"


def sector_center(front_angle, offset):
    return (front_angle + offset) % 360


def is_clear(distance_cm, clear_cm):
    if distance_cm is None:
        return False
    return distance_cm >= clear_cm


def choose_direction(front_cm, left_cm, right_cm, stop_cm, resume_cm, clear_cm, min_escape_cm, moving):
    """
    Returneaza una dintre deciziile:
    FWD, AVOID_RIGHT, AVOID_LEFT, STOP

    Reguli:
    - daca FATA este None, mergem inainte;
    - daca STANGA sau DREAPTA este None, nu o consideram blocata si nu o folosim la comparatie;
    - daca fata este blocata, alegem doar dintre lateralele care au valori valide;
    - daca fata este blocata si nu avem nicio laterala utilizabila, STOP.
    """

    # Daca nu avem date in fata, continuam inainte pana apare un obstacol valid.
    if front_cm is None:
        print("FATA=None -> nu opresc, continui FWD pana apare obstacol valid.", flush=True)
        return "FWD"

    # Stabilim daca fata este blocata
    if moving:
        front_blocked = front_cm <= stop_cm
    else:
        front_blocked = front_cm < resume_cm

    # Daca fata nu este blocata, mergem inainte
    if not front_blocked:
        return "FWD"

    # Pentru laterale, None inseamna necunoscut.
    # Nu il tratam ca blocat.
    left_known = left_cm is not None
    right_known = right_cm is not None

    left_blocked = left_known and left_cm <= clear_cm
    right_blocked = right_known and right_cm <= clear_cm

    left_escape = left_known and left_cm > min_escape_cm
    right_escape = right_known and right_cm > min_escape_cm

    print(
        f"Blocaje | FATA={front_blocked} | "
        f"STANGA={format_distance(left_cm)} cm | DREAPTA={format_distance(right_cm)} cm | "
        f"STANGA_blocata={left_blocked} | DREAPTA_blocata={right_blocked} | "
        f"STANGA_escape={left_escape} | DREAPTA_escape={right_escape}",
        flush=True
    )

    # Daca avem valori valide pe ambele parti
    if left_known and right_known:
        # Ambele laterale sunt libere/utilizabile
        if left_escape and right_escape:
            if right_cm >= left_cm:
                return "AVOID_RIGHT"
            else:
                return "AVOID_LEFT"

        # Doar dreapta este utilizabila
        if right_escape and not left_escape:
            return "AVOID_RIGHT"

        # Doar stanga este utilizabila
        if left_escape and not right_escape:
            return "AVOID_LEFT"

        # Ambele sunt prea aproape
        return "STOP"

    # Daca doar dreapta are valoare valida
    if right_known and not left_known:
        if right_escape:
            print("STANGA=None, o ignor. DREAPTA este utilizabila -> AVOID_RIGHT", flush=True)
            return "AVOID_RIGHT"
        else:
            print("STANGA=None, DREAPTA este blocata -> STOP", flush=True)
            return "STOP"

    # Daca doar stanga are valoare valida
    if left_known and not right_known:
        if left_escape:
            print("DREAPTA=None, o ignor. STANGA este utilizabila -> AVOID_LEFT", flush=True)
            return "AVOID_LEFT"
        else:
            print("DREAPTA=None, STANGA este blocata -> STOP", flush=True)
            return "STOP"

    # Daca fata este blocata, dar stanga si dreapta sunt None,
    # nu stim pe unde sa ocolim, deci oprim.
    print("FATA blocata, dar STANGA=None si DREAPTA=None -> STOP", flush=True)
    return "STOP"



def get_sector_distances_from_scan(scan, centers, args):
    front_center, left_center, right_center = centers

    front_distance = sector_distance_cm(
        scan,
        front_center,
        args.front_width,
        args.min_signal
    )

    left_distance = sector_distance_cm(
        scan,
        left_center,
        args.side_width,
        args.min_signal
    )

    right_distance = sector_distance_cm(
        scan,
        right_center,
        args.side_width,
        args.min_signal
    )

    return front_distance, left_distance, right_distance


def print_sector_distances(front_distance, left_distance, right_distance, prefix="Distante"):
    print(
        f"{prefix} | STANGA={format_distance(left_distance)} cm | "
        f"FATA={format_distance(front_distance)} cm | "
        f"DREAPTA={format_distance(right_distance)} cm",
        flush=True
    )


def read_next_distances(scan_generator, centers, args, prefix="Verificare LiDAR"):
    """
    Ia urmatoarea scanare LiDAR si calculeaza distantele pe cele 3 sectoare.
    """
    scan = next(scan_generator)

    front_distance, left_distance, right_distance = get_sector_distances_from_scan(
        scan,
        centers,
        args
    )

    print_sector_distances(
        front_distance,
        left_distance,
        right_distance,
        prefix=prefix
    )

    return front_distance, left_distance, right_distance


def move_for_duration_with_lidar_checks(
    arduino,
    last_command,
    command,
    total_time,
    scan_generator,
    centers,
    args,
    check_front
):
    """
    Executa o comanda in pasi mici.
    Dupa fiecare pas citeste LiDAR-ul.

    Daca check_front=True, se opreste daca apare obstacol in fata.
    """
    elapsed = 0.0
    step_time = args.avoid_step_time

    while elapsed < total_time:
        current_step = min(step_time, total_time - elapsed)

        print(
            f"Execut {command} pentru {current_step:.2f} secunde, apoi verific LiDAR.",
            flush=True
        )

        last_command = send_command(
            arduino,
            command,
            last_command,
            force=True
        )

        time.sleep(current_step)
        elapsed += current_step

        try:
            front_distance, left_distance, right_distance = read_next_distances(
                scan_generator,
                centers,
                args,
                prefix=f"Verificare dupa {command}"
            )
        except StopIteration:
            print("Fluxul de scanare LiDAR s-a oprit in timpul ocolirii.", flush=True)
            last_command = send_command(arduino, "STOP", last_command, force=True)
            return None, False

        if front_distance is None and left_distance is None and right_distance is None:
            print("Nu exista date valide LiDAR in timpul ocolirii -> STOP.", flush=True)
            last_command = send_command(arduino, "STOP", last_command, force=True)
            return None, False

        if check_front:
            if front_distance is None:
                print("Fata nu are date valide in timpul mersului inainte -> STOP.", flush=True)
                last_command = send_command(arduino, "STOP", last_command, force=True)
                return None, False

            if front_distance <= args.stop:
                print(
                    f"Obstacol detectat in fata in timpul mersului inainte: "
                    f"{front_distance:.0f} cm <= {args.stop} cm -> STOP.",
                    flush=True
                )
                last_command = send_command(arduino, "STOP", last_command, force=True)
                return None, False

    return last_command, True

def do_avoidance(arduino, last_command, direction, args, scan_generator, centers):
    """
    Executa ocolirea in pasi mici si verifica LiDAR-ul intre pasi.
    direction poate fi "RIGHT" sau "LEFT".
    Pentru revenire se trimite comanda opusa.
    """
    if direction == "RIGHT":
        return_direction = "LEFT"
        text_direction = "DREAPTA"
    else:
        return_direction = "RIGHT"
        text_direction = "STANGA"

    print("--------------------------------------------------", flush=True)
    print(f"Obstacol in fata. Ocolesc prin {text_direction}.", flush=True)
    print(
        f"Secventa verificata: STOP -> {direction} in pasi mici -> "
        f"verificare -> FWD in pasi mici -> {return_direction} in pasi mici -> STOP",
        flush=True
    )

    print("1) STOP inainte de ocolire.", flush=True)
    last_command = send_command(arduino, "STOP", last_command, force=True)
    time.sleep(0.15)

    print(f"2) Incep virajul {direction} cu verificari LiDAR.", flush=True)
    last_command, ok = move_for_duration_with_lidar_checks(
        arduino,
        last_command,
        direction,
        args.turn_time,
        scan_generator,
        centers,
        args,
        check_front=False
    )

    if not ok:
        print("Ocolire oprita in timpul virajului initial.", flush=True)
        print("--------------------------------------------------", flush=True)
        return None

    print("3) Verific daca fata este libera inainte de FWD.", flush=True)

    try:
        front_distance, left_distance, right_distance = read_next_distances(
            scan_generator,
            centers,
            args,
            prefix="Verificare inainte de FWD"
        )
    except StopIteration:
        print("Fluxul LiDAR s-a oprit inainte de FWD -> STOP.", flush=True)
        last_command = send_command(arduino, "STOP", last_command, force=True)
        return None

    if front_distance is None:
        print("Fata nu are date valide inainte de FWD -> STOP.", flush=True)
        last_command = send_command(arduino, "STOP", last_command, force=True)
        return None

    if front_distance <= args.stop:
        print(
            f"Fata inca este blocata dupa viraj: "
            f"{front_distance:.0f} cm <= {args.stop} cm -> STOP.",
            flush=True
        )
        last_command = send_command(arduino, "STOP", last_command, force=True)
        return None

    print(f"4) Fata libera dupa viraj: {front_distance:.0f} cm. Incep FWD cu verificari.", flush=True)
    last_command, ok = move_for_duration_with_lidar_checks(
        arduino,
        last_command,
        "FWD",
        args.side_time,
        scan_generator,
        centers,
        args,
        check_front=True
    )

    if not ok:
        print("Ocolire oprita in timpul mersului inainte.", flush=True)
        print("--------------------------------------------------", flush=True)
        return None

    print(f"5) Revin pe directia initiala cu {return_direction}, tot in pasi mici.", flush=True)
    last_command, ok = move_for_duration_with_lidar_checks(
        arduino,
        last_command,
        return_direction,
        args.turn_time,
        scan_generator,
        centers,
        args,
        check_front=False
    )

    if not ok:
        print("Ocolire oprita in timpul virajului de revenire.", flush=True)
        print("--------------------------------------------------", flush=True)
        return None

    print("6) STOP dupa ocolire.", flush=True)
    last_command = send_command(arduino, "STOP", last_command, force=True)
    time.sleep(0.20)

    print("Ocolire verificata terminata. Reiau citirea normala LiDAR.", flush=True)
    print("--------------------------------------------------", flush=True)

    return None

def do_back_stop(arduino, last_command, args):
    """
    Daca robotul este blocat in fata, stanga si dreapta,
    merge putin inapoi si apoi se opreste.
    """
    print("--------------------------------------------------", flush=True)
    print("FATA, STANGA si DREAPTA sunt blocate.", flush=True)
    print("Secventa: STOP -> BACK -> STOP", flush=True)

    print("1) STOP inainte de mers inapoi.", flush=True)
    last_command = send_command(arduino, "STOP", last_command, force=True)
    time.sleep(0.15)

    print(f"2) BACK timp de {args.back_time} secunde.", flush=True)
    last_command = send_command(arduino, "BACK", last_command, force=True)
    time.sleep(args.back_time)

    print("3) STOP dupa mers inapoi.", flush=True)
    last_command = send_command(arduino, "STOP", last_command, force=True)
    time.sleep(0.30)

    print("Robot retras in spate si oprit.", flush=True)
    print("--------------------------------------------------", flush=True)

    return None

def test_motors(args):
    print("=== TEST MOTOARE DIN RASPBERRY ===", flush=True)
    print("Arduino:", args.arduino, flush=True)
    print("Viteza:", args.speed, flush=True)
    print("Robotul trebuie sa fie ridicat, cu rotile in aer.", flush=True)
    print("", flush=True)

    arduino = serial.Serial(args.arduino, 115200, timeout=0.2)
    time.sleep(2)

    try:
        send_command(arduino, "STOP", force=True)
        time.sleep(1)

        send_command(arduino, "FWD", force=True)
        time.sleep(2)

        send_command(arduino, "STOP", force=True)
        time.sleep(1)

        send_command(arduino, "BACK", force=True)
        time.sleep(2)

        send_command(arduino, "STOP", force=True)
        time.sleep(1)

        send_command(arduino, "RIGHT", force=True)
        time.sleep(1)

        send_command(arduino, "STOP", force=True)
        time.sleep(1)

        send_command(arduino, "LEFT", force=True)
        time.sleep(1)

        send_command(arduino, "STOP", force=True)
        time.sleep(1)

    finally:
        send_command(arduino, "STOP", force=True)
        arduino.close()
        print("Test motoare terminat.", flush=True)


def calibrate_lidar(args):
    print("=== CALIBRARE LIDAR ===", flush=True)
    print("LiDAR:", args.lidar, flush=True)
    print("Pune un obiect la 20-30 cm exact in fata robotului.", flush=True)
    print("Noteaza unghiul afisat. Il vei folosi la --front.", flush=True)
    print("Oprire: Ctrl+C", flush=True)
    print("", flush=True)

    sweep = None

    try:
        sweep = open_sweep_with_timeout(args.lidar, args.lidar_open_timeout)

        try:
            sweep.set_motor_speed(5)
            sweep.set_sample_rate(500)
        except Exception as e:
            print(f"Avertisment: nu am putut seta parametrii LiDAR: {e}", flush=True)

        sweep.start_scanning()
        time.sleep(1)

        for scan in sweep.get_scans():
            if not running:
                break

            best = closest_object(scan, args.min_signal)

            if best is not None:
                angle_deg = best.angle / 1000.0
                print(
                    f"Cel mai apropiat obiect: "
                    f"unghi={angle_deg:.1f} grade, "
                    f"distanta={best.distance} cm, "
                    f"semnal={best.signal_strength}",
                    flush=True
                )

            time.sleep(0.2)

    except KeyboardInterrupt:
        print("Calibrare oprita manual.", flush=True)

    finally:
        if sweep is not None:
            try:
                sweep.__exit__(None, None, None)
            except Exception:
                pass


def run_stop_10cm(args):
    print("=== ROBOT LIDAR: NAVIGARE CU SECTOARE STANGA / FATA / DREAPTA ===", flush=True)
    print(f"LiDAR: {args.lidar}", flush=True)
    print(f"Arduino: {args.arduino}", flush=True)
    print(f"Unghi fata: {args.front}", flush=True)
    print(f"Latime sector fata: {args.front_width} grade", flush=True)
    print(f"Latime sector lateral: {args.side_width} grade", flush=True)
    print(f"Unghi lateral fata de fata: {args.side_angle} grade", flush=True)
    print(f"Viteza: {args.speed}", flush=True)
    print(f"Prag obstacol / STOP: {args.stop} cm", flush=True)
    print(f"Repornire / RESUME: {args.resume} cm", flush=True)
    print(f"Directie laterala libera daca distanta >= {args.clear} cm", flush=True)
    print(f"Directie laterala utilizabila pentru scapare daca distanta > {args.min_escape} cm", flush=True)
    print(f"Timp viraj: {args.turn_time} secunde", flush=True)
    print(f"Timp mers inainte pentru ocolire: {args.side_time} secunde", flush=True)
    print(f"Pas verificare in timpul ocolirii: {args.avoid_step_time} secunde", flush=True)
    print(f"Timp mers inapoi cand toate directiile sunt blocate: {args.back_time} secunde", flush=True)
    print(f"Delay pornire: {args.start_delay} secunde", flush=True)
    print(f"Timeout deschidere LiDAR: {args.lidar_open_timeout} secunde", flush=True)
    print(f"Numar maxim erori LiDAR: {args.max_lidar_errors}", flush=True)
    print(f"Numar maxim scanari fara date valide: {args.max_empty_scans}", flush=True)
    print("Oprire program: Ctrl+C", flush=True)
    print("", flush=True)

    arduino = None

    try:
        print("Deschid conexiunea seriala catre Arduino...", flush=True)
        arduino = serial.Serial(args.arduino, 115200, timeout=0.2)

        print("Astept 2 secunde reset Arduino...", flush=True)
        time.sleep(2)

        last_command = None

        print("Trimit STOP initial catre Arduino.", flush=True)
        last_command = send_command(arduino, "STOP", last_command, force=True)

        print(f"Astept {args.start_delay} secunde cu motoarele oprite...", flush=True)
        for i in range(args.start_delay, 0, -1):
            last_command = send_command(arduino, "STOP", last_command, force=True)
            print(f"Pornire in {i} secunde...", flush=True)
            time.sleep(1)

        moving = False
        lidar_errors = 0

        while running:
            sweep = None

            try:
                print("--------------------------------------------------", flush=True)
                print(f"Deschid LiDAR-ul, incercarea {lidar_errors + 1}/{args.max_lidar_errors}...", flush=True)

                sweep = open_sweep_with_timeout(
                    args.lidar,
                    args.lidar_open_timeout
                )

                print("LiDAR deschis cu succes.", flush=True)

                try:
                    print("Setez parametrii LiDAR...", flush=True)
                    sweep.set_motor_speed(5)
                    sweep.set_sample_rate(500)
                    print("Setari LiDAR aplicate.", flush=True)
                except Exception as e:
                    print(f"Avertisment: nu am putut seta parametrii LiDAR: {e}", flush=True)

                print("Pornesc scanarea LiDAR...", flush=True)
                sweep.start_scanning()
                time.sleep(1)

                print("Scanare pornita. Incep citirea distantelor.", flush=True)

                front_center = args.front
                left_center = sector_center(args.front, args.side_angle)
                right_center = sector_center(args.front, -args.side_angle)

                print(
                    f"Sectoare LiDAR | STANGA={left_center:.0f}° | "
                    f"FATA={front_center:.0f}° | DREAPTA={right_center:.0f}°",
                    flush=True
                )

                # Daca am ajuns aici, resetam contorul de erori
                lidar_errors = 0
                empty_scans = 0

                centers = (front_center, left_center, right_center)
                scan_generator = sweep.get_scans()

                for scan in scan_generator:
                    if not running:
                        print("running=False, ies din bucla de scanare.", flush=True)
                        break

                    front_distance = sector_distance_cm(
                        scan,
                        front_center,
                        args.front_width,
                        args.min_signal
                    )

                    left_distance = sector_distance_cm(
                        scan,
                        left_center,
                        args.side_width,
                        args.min_signal
                    )

                    right_distance = sector_distance_cm(
                        scan,
                        right_center,
                        args.side_width,
                        args.min_signal
                    )

                    print(
                        f"Distante | STANGA={format_distance(left_distance)} cm | "
                        f"FATA={format_distance(front_distance)} cm | "
                        f"DREAPTA={format_distance(right_distance)} cm",
                        flush=True
                    )

                    if front_distance is None and left_distance is None and right_distance is None:
                        empty_scans += 1
                        moving = False
                        print(
                            f"Scanare fara date valide ({empty_scans}/{args.max_empty_scans}) -> STOP",
                            flush=True
                        )
                        last_command = send_command(
                            arduino,
                            "STOP",
                            last_command,
                            force=True
                        )

                        if empty_scans >= args.max_empty_scans:
                            raise RuntimeError("Prea multe scanari consecutive fara date valide de la LiDAR.")

                        time.sleep(0.05)
                        continue

                    empty_scans = 0

                    decision = choose_direction(
                        front_distance,
                        left_distance,
                        right_distance,
                        args.stop,
                        args.resume,
                        args.clear,
                        args.min_escape,
                        moving
                    )

                    print(f"Decizie navigatie: {decision}", flush=True)

                    if decision == "FWD":
                        moving = True
                        last_command = send_command(
                            arduino,
                            "FWD",
                            last_command,
                            force=True
                        )

                    elif decision == "AVOID_RIGHT":
                        moving = False
                        last_command = do_avoidance(
                            arduino,
                            last_command,
                            "RIGHT",
                            args,
                            scan_generator,
                            centers
                        )
                        continue

                    elif decision == "AVOID_LEFT":
                        moving = False
                        last_command = do_avoidance(
                            arduino,
                            last_command,
                            "LEFT",
                            args,
                            scan_generator,
                            centers
                        )
                        continue

                    elif decision == "BACK_STOP":
                        moving = False
                        last_command = do_back_stop(
                            arduino,
                            last_command,
                            args
                        )
                        continue

                    else:
                        moving = False
                        print("Directie nesigura/blocata -> STOP", flush=True)
                        last_command = send_command(
                            arduino,
                            "STOP",
                            last_command,
                            force=True
                        )

                    time.sleep(0.05)

            except KeyboardInterrupt:
                print("KeyboardInterrupt primit. Opresc robotul.", flush=True)
                break

            except Exception as e:
                lidar_errors += 1
                moving = False

                print("EROARE LiDAR sau scanare:", flush=True)
                print(repr(e), flush=True)
                print(f"Erori LiDAR consecutive: {lidar_errors}/{args.max_lidar_errors}", flush=True)

                try:
                    print("Trimit STOP dupa eroare LiDAR.", flush=True)
                    send_command(arduino, "STOP", None, force=True)
                except Exception as stop_error:
                    print(f"Nu am putut trimite STOP dupa eroare: {stop_error}", flush=True)

                if sweep is not None:
                    try:
                        print("Inchid conexiunea LiDAR dupa eroare.", flush=True)
                        sweep.__exit__(None, None, None)
                    except Exception:
                        pass

                if lidar_errors >= args.max_lidar_errors:
                    print("Prea multe erori LiDAR. Opresc programul ca sa nu intre in loop infinit.", flush=True)
                    try:
                        send_command(arduino, "STOP", None, force=True)
                    except Exception:
                        pass
                    sys.exit(2)

                print(f"Astept {args.lidar_retry_delay} secunde, apoi reincerc LiDAR-ul.", flush=True)
                time.sleep(args.lidar_retry_delay)

            finally:
                if sweep is not None:
                    try:
                        sweep.__exit__(None, None, None)
                    except Exception:
                        pass

    except KeyboardInterrupt:
        print("Program oprit manual.", flush=True)

    finally:
        print("STOP final catre Arduino.", flush=True)

        if arduino is not None:
            try:
                send_command(arduino, "STOP", None, force=True)
            except Exception:
                pass

            try:
                arduino.close()
                print("Conexiune Arduino inchisa.", flush=True)
            except Exception:
                pass

        print("Program inchis. Motoare oprite.", flush=True)


def main():
    parser = argparse.ArgumentParser()

    parser.add_argument("--arduino", default="/dev/ttyUSB1")
    parser.add_argument("--lidar", default="/dev/ttyUSB0")

    parser.add_argument("--speed", type=int, default=86)

    parser.add_argument("--front", type=float, default=0.0)

    # Pastram --width pentru compatibilitate cu scripturile vechi,
    # dar logica noua foloseste --front-width.
    parser.add_argument("--width", type=float, default=None)
    parser.add_argument("--front-width", type=float, default=60)
    parser.add_argument("--side-width", type=float, default=70)
    parser.add_argument("--side-angle", type=float, default=75)
    parser.add_argument("--clear", type=float, default=35)
    parser.add_argument("--min-escape", type=float, default=20)

    parser.add_argument("--stop", type=float, default=20.0)
    parser.add_argument("--resume", type=float, default=24.0)

    parser.add_argument("--turn-time", type=float, default=0.45)
    parser.add_argument("--side-time", type=float, default=0.80)
    parser.add_argument("--back-time", type=float, default=0.60)
    parser.add_argument("--avoid-step-time", type=float, default=0.15)

    parser.add_argument("--lidar-open-timeout", type=int, default=8)
    parser.add_argument("--max-lidar-errors", type=int, default=3)
    parser.add_argument("--lidar-retry-delay", type=float, default=3.0)
    parser.add_argument("--max-empty-scans", type=int, default=30)

    parser.add_argument("--start-delay", type=int, default=10)

    parser.add_argument("--min-signal", type=int, default=10)

    parser.add_argument("--test-motors", action="store_true")
    parser.add_argument("--calibrate", action="store_true")

    args = parser.parse_args()

    args.speed = max(0, min(255, args.speed))

    # Daca cineva foloseste inca --width, il folosim ca latime pentru fata,
    # ca sa nu se strice comenzile mai vechi din start_robot.sh.
    if args.width is not None:
        args.front_width = args.width

    if args.test_motors:
        test_motors(args)
    elif args.calibrate:
        calibrate_lidar(args)
    else:
        run_stop_10cm(args)


if __name__ == "__main__":
    main()