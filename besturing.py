"""Eigen besturingspagina voor de robot, helemaal in Python met Flask.

Starten:   ./besturing.sh          (echt rijden)
           ./besturing.sh --proef  (alles werkt, maar de wielen staan stil)
Stoppen:   Ctrl+C
"""
import argparse
import atexit
import csv
import glob
import hmac
import os
import re
import secrets
import shutil
import signal
import statistics
import sys
import threading
import time
import warnings

import board
import cv2
from adafruit_motor import motor, servo
from adafruit_pca9685 import PCA9685
from flask import Flask, Response, abort, jsonify, redirect, render_template, request, send_from_directory
from gpiozero import DistanceSensor
from picamera2 import Picamera2
from picamera2.encoders import H264Encoder
from picamera2.outputs import PyavOutput

HIER = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HIER, ".."))
from robot import lees_adc, software_uit

warnings.filterwarnings("ignore")

# ---------- Instellingen ----------
POORT = 5001
MAX = 60           # hoogste vermogen in %
LOSLATEN = 0.6     # zoveel seconden zonder bericht van de browser: stoppen

SNEL, LANGZAAM, DRAAIEN = 40, 30, 45   # vermogen bij zelf rijden
STOP_CM, REM_CM = 35, 70               # dichterbij: ontwijken / langzaam rijden
SLIM_SECONDEN = 120                    # zelf rijden stopt altijd na deze tijd

OPNAMES = os.path.join(HIER, "opnames")   # hier komen foto's en video's
VIDEO_MINUTEN = 10                     # een video stopt altijd na deze tijd
MINSTENS_VRIJ_GB = 1                   # minder ruimte op de kaart: niet opnemen

LEERDATA = os.path.join(HIER, "leerdata")  # hier komen de foto's om van te leren
LEER_PAUZE = 0.25                      # zoveel seconden tussen twee leerfoto's
LEER_MINUTEN = 10                      # verzamelen stopt altijd na deze tijd
LEER_VERSCHIL = 4                      # lijkt een foto te veel op de vorige: overslaan


# ---------- Wielen en kop ----------
class Robot:
    def __init__(self, proef):
        self.proef = proef
        self.slot = threading.Lock()
        self.pca = PCA9685(board.I2C(), address=0x5F)
        self.pca.frequency = 50
        self.linker = [motor.DCMotor(self.pca.channels[p], self.pca.channels[m]) for p, m in ((15, 14), (12, 13))]
        self.rechter = [motor.DCMotor(self.pca.channels[p], self.pca.channels[m]) for p, m in ((11, 10), (8, 9))]
        self.servos = [servo.Servo(self.pca.channels[k], min_pulse=500, max_pulse=2400, actuation_range=180) for k in (0, 1)]
        self.hoek = [90, 90]
        self.snelheid = (0, 0)
        self.kijk(0, 90)
        self.kijk(1, 90)

    def gas(self, links, rechts):
        """Zet de wielen aan. Positief is vooruit, negatief is achteruit."""
        links, rechts = (max(-MAX, min(MAX, v)) for v in (links, rechts))
        with self.slot:
            self.snelheid = (links, rechts)
            if self.proef:
                return
            for wielen, v in ((self.linker, links), (self.rechter, rechts)):
                for wiel in wielen:
                    wiel.throttle = -v / 100 if v else None   # min: zo zijn de motoren aangesloten

    def stop(self):
        self.gas(0, 0)

    def kijk(self, nummer, hoek):
        """Servo 0: 135 is links, 45 is rechts. Servo 1: omhoog en omlaag."""
        with self.slot:
            self.hoek[nummer] = max(30, min(150, hoek))
            self.servos[nummer].angle = self.hoek[nummer]


# ---------- Afstand ----------
class Afstandssensor(DistanceSensor):
    """Onthoudt wanneer er voor het laatst een echte meting was."""
    def _read(self):
        global laatste_echo
        waarde = super()._read()
        if waarde is not None:
            laatste_echo = time.monotonic()
        return waarde


def afstand():
    """Afstand in cm, of None als de sensor niets meet."""
    if time.monotonic() - laatste_echo > 0.7:
        return None
    return sensor.distance * 100


# ---------- Camera: een draad maakt beelden, elke browser krijgt het nieuwste ----------
class Camera:
    def __init__(self):
        self.beeld = None
        self.klein = None         # hetzelfde beeld als getallen, voor het leren
        self.nummer = 0
        self.nieuw = threading.Condition()
        self.picam = Picamera2()
        # main is groot, voor foto's en video's. lores is klein, voor het beeld op de pagina.
        self.picam.configure(self.picam.create_video_configuration(
            main={"size": (1296, 972), "format": "RGB888"}, lores={"size": (640, 480), "format": "YUV420"}))
        self.opname_slot = threading.Lock()
        self.encoder = None
        self.video = None         # naam van de video die nu wordt opgenomen
        self.video_begin = 0
        self.picam.start()
        threading.Thread(target=self.maak_beelden, daemon=True).start()

    def maak_beelden(self):
        while True:
            klein = cv2.cvtColor(self.picam.capture_array("lores"), cv2.COLOR_YUV2BGR_I420)
            goed, jpeg = cv2.imencode(".jpg", klein, [cv2.IMWRITE_JPEG_QUALITY, 75])
            if goed:
                with self.nieuw:
                    self.beeld = jpeg.tobytes()
                    self.klein = klein
                    self.nummer += 1
                    self.nieuw.notify_all()
            time.sleep(0.03)      # ongeveer 20 beelden per seconde

    def stroom(self):
        gezien = 0
        while True:
            with self.nieuw:
                if not self.nieuw.wait_for(lambda: self.nummer != gezien, timeout=5):
                    return        # camera hapert: de pagina maakt zelf opnieuw verbinding
                beeld, gezien = self.beeld, self.nummer
            yield (b"--beeld\r\nContent-Type: image/jpeg\r\nContent-Length: "
                   + str(len(beeld)).encode() + b"\r\n\r\n" + beeld + b"\r\n")

    def foto(self):
        naam = nieuwe_naam("foto", "jpg")
        if not cv2.imwrite(os.path.join(OPNAMES, naam), self.picam.capture_array("main"), [cv2.IMWRITE_JPEG_QUALITY, 92]):
            raise OSError("Foto opslaan is niet gelukt")
        return naam

    def start_video(self):
        with self.opname_slot:
            if self.video is None:
                naam = nieuwe_naam("video", "mp4")
                encoder = H264Encoder(bitrate=6_000_000)
                self.picam.start_encoder(encoder, PyavOutput(os.path.join(OPNAMES, naam)), name="main")
                self.encoder, self.video, self.video_begin = encoder, naam, time.monotonic()
            return self.video

    def stop_video(self):
        with self.opname_slot:
            naam = self.video
            if naam is not None:
                self.video = None
                self.picam.stop_encoder(self.encoder)
                pad = os.path.join(OPNAMES, naam)
                if not os.path.exists(pad) or os.path.getsize(pad) < 1000:
                    raise OSError("Video opslaan is niet gelukt")
            return naam

    def video_seconden(self):
        return None if self.video is None else int(time.monotonic() - self.video_begin)


def nieuwe_naam(soort, einde):
    """Bijvoorbeeld foto_2027-01-01_12-30-05.jpg. Geeft een fout als de kaart bijna vol is."""
    os.makedirs(OPNAMES, exist_ok=True)
    if shutil.disk_usage(OPNAMES).free < MINSTENS_VRIJ_GB * 1e9:
        raise OSError("De geheugenkaart is bijna vol")
    basis = f"{soort}_{time.strftime('%Y-%m-%d_%H-%M-%S')}"
    naam, n = f"{basis}.{einde}", 2
    while os.path.exists(os.path.join(OPNAMES, naam)):
        naam, n = f"{basis}_{n}.{einde}", n + 1
    return naam


# ---------- Leren: foto's verzamelen, met de gemeten afstand erbij ----------
class Verzamelaar:
    """Elke keer dat je verzamelt, komt er een map bij met foto's en een labels.csv.

    De afstandssensor is de leraar: dichterbij dan STOP_CM is "geblokkeerd", anders "vrij".
    In labels.csv staat de afstand zelf, dus die grens kun je later nog veranderen.
    """
    KOPPEN = ["bestand", "afstand_cm", "handmatig", "links", "rechts", "kop_lr", "kop_od"]

    def __init__(self):
        self.slot = threading.Lock()
        self.einde = threading.Event()
        self.draad = None
        self.map = None
        self.vorige = None
        self.nummer = 0
        self.melding = "Uit"
        self.aantal = {"vrij": 0, "geblokkeerd": 0}
        for bestand in glob.glob(os.path.join(LEERDATA, "*", "labels.csv")):
            with open(bestand, newline="") as f:
                for rij in csv.DictReader(f):
                    self.aantal[self.soort(float(rij["afstand_cm"] or 0), rij["handmatig"])] += 1

    @staticmethod
    def soort(cm, handmatig):
        return handmatig or ("geblokkeerd" if cm <= STOP_CM else "vrij")

    def bezig(self):
        return self.draad is not None and self.draad.is_alive()

    def nieuwe_map(self):
        if shutil.disk_usage(HIER).free < MINSTENS_VRIJ_GB * 1e9:
            raise OSError("De geheugenkaart is bijna vol")
        self.map = os.path.join(LEERDATA, time.strftime("%Y-%m-%d_%H-%M-%S"))
        os.makedirs(self.map)
        with open(os.path.join(self.map, "labels.csv"), "w", newline="") as f:
            csv.writer(f).writerow(self.KOPPEN)
        self.nummer, self.vorige = 0, None

    def start(self):
        with self.slot:
            if self.bezig():
                return
            self.nieuwe_map()
            self.melding = "Verzamelt"
            self.einde.clear()
            self.draad = threading.Thread(target=self.verzamel, daemon=True)
            self.draad.start()

    def stop(self):
        self.einde.set()
        if self.bezig():
            self.draad.join(2)

    def bewaar(self, handmatig=""):
        """Bewaar een foto. Geeft False als de foto niet nuttig is."""
        with self.slot:
            beeld, cm = camera.klein, afstand()
            if beeld is None or (cm is None and not handmatig):
                return False
            if handmatig and not self.bezig():    # de knop werkt ook zonder verzamelen
                if self.map is None:
                    self.nieuwe_map()
                elif shutil.disk_usage(HIER).free < MINSTENS_VRIJ_GB * 1e9:
                    raise OSError("De geheugenkaart is bijna vol")
            foto = cv2.resize(beeld, (320, 240), interpolation=cv2.INTER_AREA)
            mini = cv2.cvtColor(cv2.resize(foto, (32, 24), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2GRAY)
            if not handmatig and self.vorige is not None and cv2.absdiff(mini, self.vorige).mean() < LEER_VERSCHIL:
                return False
            naam = f"{self.nummer + 1:05d}.jpg"
            if not cv2.imwrite(os.path.join(self.map, naam), foto, [cv2.IMWRITE_JPEG_QUALITY, 90]):
                raise OSError("Foto opslaan is niet gelukt")
            with open(os.path.join(self.map, "labels.csv"), "a", newline="") as f:
                csv.writer(f).writerow([naam, "" if cm is None else round(cm, 1), handmatig, *robot.snelheid, *robot.hoek])
            self.nummer += 1
            self.vorige = mini
            self.aantal[self.soort(cm, handmatig)] += 1
            return True

    def verzamel(self):
        klaar = time.monotonic() + LEER_MINUTEN * 60
        try:
            while not self.einde.wait(LEER_PAUZE):
                if time.monotonic() > klaar:
                    self.melding = f"Gestopt: de {LEER_MINUTEN} minuten zijn om. Druk op Start verzamelen om door te gaan."
                    return
                if self.nummer % 100 == 99 and shutil.disk_usage(HIER).free < MINSTENS_VRIJ_GB * 1e9:
                    raise OSError("De geheugenkaart is bijna vol")
                self.bewaar()
            self.melding = "Uit"
        except Exception as fout:
            self.melding = f"Gestopt door een fout: {fout}"


# ---------- Zelf rijden ----------
class Gestopt(Exception):
    pass


class SlimRijden:
    def __init__(self):
        self.draad = None
        self.einde = threading.Event()
        self.melding = "Uit"

    def bezig(self):
        return self.draad is not None and self.draad.is_alive()

    def start(self):
        if not self.bezig():
            self.einde.clear()
            self.melding = "Gestart"
            self.draad = threading.Thread(target=self.rijd, daemon=True)
            self.draad.start()

    def stop(self):
        self.einde.set()
        if self.bezig():
            self.draad.join(2)
        robot.stop()

    def wacht(self, seconden):
        """Wachten dat meteen ophoudt als iemand op stop drukt."""
        if self.einde.wait(seconden):
            raise Gestopt("Gestopt")

    def meet(self):
        cm = afstand()
        if cm is None:
            raise Gestopt("Gestopt: de afstandssensor meet niets")
        return cm

    def even(self, links, rechts, seconden):
        robot.gas(links, rechts)
        self.wacht(seconden)
        robot.stop()

    def kijk(self, hoek):
        robot.kijk(0, hoek)
        self.wacht(0.6)
        metingen = []
        for _ in range(3):
            metingen.append(self.meet())
            self.wacht(0.07)
        return statistics.median(metingen)

    def ontwijk(self):
        robot.stop()
        links, rechts = self.kijk(135), self.kijk(45)
        self.kijk(90)
        kant = 1 if rechts >= links else -1
        self.melding = f"Links {links:.0f} cm, rechts {rechts:.0f} cm: naar {'rechts' if kant == 1 else 'links'}"
        self.even(-LANGZAAM, -LANGZAAM, 0.8 if max(links, rechts) < STOP_CM else 0.2)
        for _ in range(12):
            self.even(kant * DRAAIEN, -kant * DRAAIEN, 0.25)
            self.wacht(0.3)
            if self.meet() > STOP_CM + 15:
                return

    def rijd(self):
        try:
            robot.kijk(0, 90)
            robot.kijk(1, 90)
            self.wacht(0.8)
            klaar = time.monotonic() + SLIM_SECONDEN
            ijkpunt, ijktijd = self.meet(), time.monotonic()
            while time.monotonic() < klaar:
                cm, nu = self.meet(), time.monotonic()
                if abs(cm - ijkpunt) > 3 or cm > 190 or robot.proef:
                    ijkpunt, ijktijd = cm, nu
                vast = nu - ijktijd > 2.5
                if cm <= STOP_CM or vast:
                    if vast:
                        self.melding = "Ik zit vast, achteruit"
                        self.even(-SNEL, -SNEL, 0.6)
                    self.ontwijk()
                    ijkpunt, ijktijd = self.meet(), time.monotonic()
                else:
                    self.melding = "Rijdt"
                    v = LANGZAAM if cm < REM_CM else SNEL
                    robot.gas(v, v)
                self.wacht(0.05)
            self.melding = "Klaar: de tijd is om"
        except Gestopt as reden:
            self.melding = str(reden)
        except Exception as fout:
            self.melding = f"Gestopt door een fout: {fout}"
        finally:
            robot.stop()


# ---------- Webpagina ----------
app = Flask(__name__, template_folder=HIER)
CODE = secrets.token_urlsafe(8)
laatste_bericht = 0
RICHTING = {"vooruit": (1, 1), "achteruit": (-1, -1), "links": (-1, 1), "rechts": (1, -1)}


@app.before_request
def controleer_code():
    """Alleen wie de link met de code heeft, mag meekijken en sturen."""
    gegeven = request.args.get("code") or request.cookies.get("robotcode") or ""
    if not hmac.compare_digest(gegeven.encode(), CODE.encode()):
        abort(403, "Gebruik de link met de code die in de terminal staat.")


@app.get("/")
def pagina():
    if "code" in request.args:
        antwoord = redirect("/")
        antwoord.set_cookie("robotcode", CODE, httponly=True, samesite="Strict")
        return antwoord
    return render_template("besturing.html", proef=robot.proef, max=MAX)


@app.get("/camera")
def camerabeeld():
    return Response(camera.stroom(), mimetype="multipart/x-mixed-replace; boundary=beeld",
                    headers={"Cache-Control": "no-store"})


@app.post("/rijd/<kant>")
def rijd(kant):
    global laatste_bericht
    if kant not in RICHTING:
        abort(404)
    if slim.bezig():
        slim.stop()
    v = max(0, min(MAX, request.args.get("snelheid", 40, type=int)))
    links, rechts = RICHTING[kant]
    laatste_bericht = time.monotonic()
    robot.gas(links * v, rechts * v)
    return "", 204


@app.post("/stop")
def stop():
    slim.stop()
    return "", 204


@app.post("/kop/<kant>")
def kop(kant):
    stap = {"links": (0, 10), "rechts": (0, -10), "omhoog": (1, 10), "omlaag": (1, -10)}
    if slim.bezig():
        return "", 204
    if kant == "midden":
        robot.kijk(0, 90)
        robot.kijk(1, 90)
    elif kant in stap:
        nummer, graden = stap[kant]
        robot.kijk(nummer, robot.hoek[nummer] + graden)
    else:
        abort(404)
    return "", 204


@app.post("/slim")
def slim_starten():
    slim.start()
    return "", 204


@app.post("/foto")
def foto_maken():
    try:
        return jsonify(naam=camera.foto())
    except OSError as fout:
        return jsonify(fout=str(fout)), 507


@app.post("/video/<actie>")
def video(actie):
    try:
        if actie == "start":
            return jsonify(naam=camera.start_video())
        if actie == "stop":
            return jsonify(naam=camera.stop_video())
    except OSError as fout:
        return jsonify(fout=str(fout)), 507
    abort(404)


@app.get("/opnames")
def opnames():
    """De opnames, nieuwste eerst. De video die nog loopt, staat er niet bij."""
    lijst = []
    if os.path.isdir(OPNAMES):
        for bestand in os.scandir(OPNAMES):
            if bestand.name.endswith((".jpg", ".mp4")) and bestand.name != camera.video:
                info = bestand.stat()
                lijst.append({"naam": bestand.name, "mb": round(info.st_size / 1e6, 1), "tijd": info.st_mtime})
    return jsonify(sorted(lijst, key=lambda b: b["tijd"], reverse=True))


@app.get("/opnames/<naam>")
def opname(naam):
    return send_from_directory(OPNAMES, naam, as_attachment="download" in request.args)


@app.post("/opnames/<naam>/wis")
def opname_wissen(naam):
    # Alleen bestanden die deze pagina zelf heeft gemaakt, en niet de video die nog loopt.
    if not re.fullmatch(r"(foto|video)_[0-9_-]+\.(jpg|mp4)", naam):
        abort(404)
    if naam == camera.video:
        return jsonify(fout="Deze video loopt nog. Stop hem eerst."), 409
    try:
        os.remove(os.path.join(OPNAMES, naam))
    except FileNotFoundError:
        pass                  # al gewist, bijvoorbeeld vanaf je telefoon
    except OSError as fout:
        return jsonify(fout=f"Wissen is niet gelukt: {fout.strerror}"), 500
    return jsonify(naam=naam)


@app.post("/leren/<actie>")
def leren(actie):
    try:
        if actie == "start":
            leer.start()
        elif actie == "stop":
            leer.stop()
        elif actie == "geblokkeerd":
            if not leer.bewaar("geblokkeerd"):
                return jsonify(fout="Er is nog geen camerabeeld. Probeer het zo nog eens."), 503
        else:
            abort(404)
    except OSError as fout:
        return jsonify(fout=str(fout)), 507
    return jsonify(aantal=leer.aantal)


@app.get("/status")
def status():
    cm = afstand()
    return jsonify(afstand=None if cm is None else round(cm), accu=round(accu, 1),
                   slim=slim.bezig(), melding=slim.melding, wielen=robot.snelheid,
                   video=camera.video_seconden(),
                   leren={"bezig": leer.bezig(), "melding": leer.melding, **leer.aantal})


def bewaak():
    """Stopt de wielen als de browser niets meer stuurt, en meet de accu."""
    global accu
    volgende = 0
    while True:
        if robot.snelheid != (0, 0) and not slim.bezig() and time.monotonic() - laatste_bericht > LOSLATEN:
            robot.stop()
        if (camera.video_seconden() or 0) > VIDEO_MINUTEN * 60:
            try:
                camera.stop_video()
            except OSError as fout:
                print(fout, flush=True)
        if time.monotonic() > volgende:
            try:
                accu = lees_adc(0) / 255 * 5.2 * 4
            except OSError:
                pass
            volgende = time.monotonic() + 5
        time.sleep(0.05)


if __name__ == "__main__":
    opties = argparse.ArgumentParser()
    opties.add_argument("--proef", action="store_true", help="wielen blijven stilstaan")
    opties = opties.parse_args()

    software_uit()
    accu = 0.0
    laatste_echo = time.monotonic()
    robot = Robot(opties.proef)
    atexit.register(robot.stop)
    for sein in (signal.SIGTERM, signal.SIGHUP):      # ook stoppen als de terminal dichtgaat
        signal.signal(sein, lambda *_: sys.exit())
    sensor = Afstandssensor(echo=24, trigger=23, max_distance=2, queue_len=3)
    camera = Camera()
    atexit.register(camera.stop_video)     # een lopende video netjes afmaken
    slim = SlimRijden()
    leer = Verzamelaar()
    threading.Thread(target=bewaak, daemon=True).start()

    adres = os.popen("hostname -I").read().split()
    print("\nOpen deze link in je browser" + (" (PROEF: wielen staan stil)" if opties.proef else "") + ":")
    for ip in [a for a in adres if "." in a]:
        print(f"   http://{ip}:{POORT}/?code={CODE}")
    print("Stoppen: Ctrl+C\n", flush=True)
    import logging
    logging.getLogger("werkzeug").setLevel(logging.ERROR)
    app.run(host="0.0.0.0", port=POORT, threaded=True)
