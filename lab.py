"""Constants shared with the simulated wheel controller."""
from math import *
from pathlib import Path
import json
ROOT=Path(__file__).resolve().parent
LANES={'block':0.}
R=.065
TRACK=.32
def wheels(v,w):
    return (v-w*TRACK/2)/R,(v+w*TRACK/2)/R
