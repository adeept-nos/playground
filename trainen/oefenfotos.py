"""Maakt nagemaakte foto's, zodat je het notebook kunt proberen zonder robot.

De mappen zien er net zo uit als leerdata van de robot: foto's met een labels.csv.
"""
import csv
import os

import cv2
import numpy as np


def teken(cm, muur, vloer, voorwerp, x, licht, rng):
    """Een kamer met een voorwerp dat groter wordt als het dichterbij is."""
    foto = np.zeros((240, 320, 3), np.float32)
    foto[:110] = muur
    foto[110:] = vloer * np.linspace(0.7, 1.1, 130)[:, None, None]
    breed, onder = int(4500 / cm), int(110 + 2600 / cm)
    cv2.rectangle(foto, (x - breed // 2, onder - int(breed * 1.3)), (x + breed // 2, onder), voorwerp.tolist(), -1)
    foto = foto * licht + rng.normal(0, 6, foto.shape)
    return np.clip(cv2.GaussianBlur(foto, (3, 3), 0), 0, 255).astype(np.uint8)


def maak(doel, sessies=6, per_sessie=200, seed=1):
    rng = np.random.default_rng(seed)
    for s in range(sessies):
        pad = os.path.join(doel, f"oefen_{s + 1}")
        os.makedirs(pad, exist_ok=True)
        cm = 120.0
        with open(os.path.join(pad, "labels.csv"), "w", newline="") as f:
            schrijf = csv.writer(f)
            schrijf.writerow(["bestand", "afstand_cm", "handmatig", "links", "rechts", "kop_lr", "kop_od"])
            for i in range(per_sessie):
                if i % 20 == 0:      # de robot draait: een nieuw uitzicht
                    muur, vloer, voorwerp = rng.uniform(60, 230, (3, 3))
                    x, licht, cm = int(rng.integers(90, 230)), rng.uniform(0.5, 1.1), rng.uniform(60, 160)
                cm = max(8, cm - rng.uniform(1, 9))
                x = int(np.clip(x + rng.integers(-4, 5), 60, 260))
                naam = f"{i + 1:05d}.jpg"
                cv2.imwrite(os.path.join(pad, naam), teken(cm, muur, vloer, voorwerp, x, licht, rng))
                gemeten, hand = cm, ""
                if rng.random() < 0.04:       # de sensor vergist zich soms, net als in het echt
                    gemeten = 150.0
                    hand = "geblokkeerd" if cm <= 35 and rng.random() < 0.5 else ""
                schrijf.writerow([naam, round(gemeten, 1), hand, 40, 40, 90, 90])
