"""What to buy for one robot. Prices in US dollars, looked up on 17 December 2026.

grams: from the shop's page if `sure`, otherwise my estimate. price None: depends on where you buy."""
from collections import namedtuple

Part = namedtuple("Part", "name number count price grams sure link x")      # x: middle, mm ahead of the axle

PARTS = [
    Part("Gearmotor 100:1 6 V with encoder and cable, 150 rpm", "E-S Motor 12SG-N20VA-100-EN", 2, 7.50, 12.0, False,
         "https://www.robotshop.com/products/e-s-motor-6v-1001-micro-metal-gearmotor-w-encoder-cable-150rpm", 0),
    Part("Wheels 40 x 7 mm, pair", "Pololu 1452", 1, 5.45, 7.0, False, "https://www.pololu.com/product/1452", 0),
    Part("Ball caster 3/8 inch, metal ball", "Pololu 951", 1, 2.95, 4.0, True,
         "https://www.pololu.com/product/951", -46),
    Part("Line sensor QTR-MD-05RC", "Pololu 4145", 1, 7.02, 1.9, True, "https://www.pololu.com/product/4145", 43),
    Part("Motor driver TB6612FNG", "Pololu 713", 1, 4.95, 1.5, True, "https://www.pololu.com/product/713", 22),
    Part("Step-down regulator MP1584EN, set to 5.0 V", "any shop", 1, 3.93, 3.0, False, "", 42),
    Part("ESP32 DevKitC, 38 pins", "Adafruit 3269", 1, 15.00, 9.6, True, "https://www.adafruit.com/product/3269", 38),
    Part("Servo MG90S", "Proto Supplies", 1, 5.49, 13.4, True,
         "https://protosupplies.com/product/servo-motor-micro-mg90s/", 16),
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
