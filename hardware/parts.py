"""What to buy for one robot. Prices in US dollars, looked up on 17 December 2026.

grams: from the shop's page if `sure`, otherwise my estimate. price None: depends on where you buy."""
from collections import namedtuple

Part = namedtuple("Part", "name number count price grams sure link x")      # x: middle, mm ahead of the axle

PARTS = [
    Part("Gearmotor 100:1 HP 6 V with encoder, side connector", "Pololu 5165", 2, 29.95, 11.0, True,
         "https://www.pololu.com/product/5165", 0),
    Part("Encoder cable, 6-pin JST SH, 12 cm", "Pololu 4762", 2, 2.10, 2.0, False,
         "https://www.pololu.com/product/4762", 10),
    Part("Wheels 40 x 7 mm, pair", "Pololu 1452", 1, 5.45, 7.0, False, "https://www.pololu.com/product/1452", 0),
    Part("Ball caster 3/8 inch, plastic ball", "Pololu 950", 1, 2.95, 0.85, True,
         "https://www.pololu.com/product/950", -46),
    Part("Line sensor QTR-MD-05RC", "Pololu 4145", 1, 7.02, 1.9, True, "https://www.pololu.com/product/4145", 43),
    Part("Motor driver TB6612FNG", "Pololu 713", 1, 4.95, 1.5, True, "https://www.pololu.com/product/713", 22),
    Part("5 V regulator D36V28F5", "Pololu 3782", 1, 31.95, 3.0, False, "https://www.pololu.com/product/3782", 42),
    Part("ESP32 Feather V2", "Adafruit 5400", 1, 19.95, 6.0, True, "https://www.adafruit.com/product/5400", 42),
    Part("Servo MG90D", "Adafruit 1143", 1, 9.95, 13.4, True, "https://www.adafruit.com/product/1143", 16),
    Part("Holder for 6 AA, back to back (58 x 48 x 29 mm)", "Pololu 1156", 1, 3.89, 15.6, True,
         "https://www.pololu.com/product/1156", -30.5),
    Part("AA NiMH cell, 1900 mAh (eneloop BK-3MCCE)", "any shop", 6, None, 27.0, True,
         "https://www.panasonic.com/my/consumer/batteries/rechargeable/eneloop/bk-3mcce2bt7.specs.html", -30.5),
    Part("Small parts: switch and slow 3 A fuse with holder, 1N5817 diode, 470 uF and 100 uF capacitors (10 V or more), "
         "200k and 100k resistors, wire", "any shop", 1, None, 20.0, False, "", 0),
    Part("Screws M1.6, M2, M2.5; two 3 mm steel rods, 30 mm long", "any shop", 1, None, 12.0, False, "", 0),
    Part("Printed parts: base, motor clamp, servo holder, lift plate", "printed", 1, None, 85.0, False, "", 0),
]


def robot_grams():
    return sum(p.grams * p.count for p in PARTS)


def robot_price():
    """Everything with a known price."""
    return sum(p.price * p.count for p in PARTS if p.price)
