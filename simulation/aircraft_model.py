"""AeroLab Trainer: an illustrative complete aircraft, not a measured product.

Uses AeroSandbox's AeroBuildup model. Geometry and mass assumptions are ours.
Upstream: https://github.com/peterdsharpe/AeroSandbox
Method: https://peterdsharpe.github.io/AeroSandbox/06-aircraft-aerodynamics.html
Geometry axes: x aft, y right, z up; metres, kilograms, seconds throughout.
"""
import aerosandbox as asb
import numpy as np

COMPONENTS = [
    dict(name="Wing", mass=.55, x=.12, z=.05, iyy=.006),
    dict(name="Fuselage", mass=.52, x=.28, z=0, iyy=.09),
    dict(name="Tail and boom", mass=.13, x=1., z=.08, iyy=.001),
    dict(name="Battery", mass=.55, x=-.05, z=-.015, iyy=.002),
    dict(name="Motor and propeller", mass=.18, x=-.35, z=0, iyy=.0004),
    dict(name="Landing gear", mass=.16, x=.17, z=-.12, iyy=.001),
    dict(name="Avionics", mass=.11, x=.10, z=.01, iyy=.0002),
]
EMPTY_MASS = sum(p['mass'] for p in COMPONENTS)
CG = [sum(p['mass'] * p['x'] for p in COMPONENTS) / EMPTY_MASS, 0,
      sum(p['mass'] * p['z'] for p in COMPONENTS) / EMPTY_MASS]
IYY = sum(p['iyy'] + p['mass'] * ((p['x'] - CG[0])**2 + (p['z'] - CG[2])**2)
          for p in COMPONENTS)

def aircraft(elevator=0):
    elevator_control = [asb.ControlSurface(name="Elevator", symmetric=True,
                                          hinge_point=.70, deflection=elevator)]
    return asb.Airplane(name="AeroLab Trainer 1.8", xyz_ref=CG, wings=[
        asb.Wing(name="Main wing", symmetric=True, xsecs=[
            asb.WingXSec(xyz_le=[0,0,.05], chord=.34, twist=2, airfoil=asb.Airfoil('naca2412')),
            asb.WingXSec(xyz_le=[.04,.9,.10], chord=.26, twist=2, airfoil=asb.Airfoil('naca2412')),
        ]),
        asb.Wing(name="Horizontal tail", symmetric=True, xsecs=[
            asb.WingXSec(xyz_le=[.92,0,.03], chord=.18, airfoil=asb.Airfoil('naca0012'), control_surfaces=elevator_control),
            asb.WingXSec(xyz_le=[.97,.35,.045], chord=.14, airfoil=asb.Airfoil('naca0012'), control_surfaces=elevator_control),
        ]),
        asb.Wing(name="Vertical tail", symmetric=False, xsecs=[
            asb.WingXSec(xyz_le=[.96,0,.03], chord=.22, airfoil=asb.Airfoil('naca0012')),
            asb.WingXSec(xyz_le=[1.04,0,.30], chord=.12, airfoil=asb.Airfoil('naca0012')),
        ]),
    ], fuselages=[asb.Fuselage(name="Fuselage", xsecs=[
        asb.FuselageXSec(xyz_c=[x,0,-.02], radius=r) for x,r in
        [(-.45,.004),(-.30,.055),(0,.075),(.4,.055),(.8,.025),(1.15,.008)]
    ])])

class ReferenceAir(asb.Atmosphere):
    """Control Re independently and suppress compressibility (M < 0.1 app envelope)."""
    def __init__(self, reynolds, chord):
        super().__init__(altitude=0)
        self.mu = 1.225 * 20 * chord / reynolds
    def density(self): return 1.225
    def dynamic_viscosity(self): return self.mu
    def speed_of_sound(self): return 1e9

def coefficients(reynolds, alpha, elevator, pitch_rate=0):
    plane = aircraft(elevator)
    air = ReferenceAir(reynolds, plane.c_ref)
    result = asb.AeroBuildup(airplane=plane, op_point=asb.OperatingPoint(
        atmosphere=air, velocity=20, alpha=alpha, q=pitch_rate)).run()
    return {key: np.asarray(result[key], dtype=float) for key in ['CL','CD','Cm']}

def metadata():
    plane = aircraft()
    return dict(name=plane.name, emptyMassKg=EMPTY_MASS, components=COMPONENTS,
                cgM=CG, pitchInertiaKgM2=IYY, wingAreaM2=float(plane.s_ref),
                spanM=float(plane.b_ref), chordM=float(plane.c_ref),
                gearXMetres=.17, cgHeightM=.18, gearDragCoefficient=.012,
                maxElectricalPowerW=350, motorEfficiency=.85, propellerFigureOfMerit=.70,
                propellerDiameterM=.3048, batteryWh=74, usableBatteryFraction=.8,
                avionicsPowerW=5, rollingFriction=.035,
                geometry=dict(wing=[[0,0,.05,.34],[.04,.9,.10,.26]],
                              horizontalTail=[[.92,0,.03,.18],[.97,.35,.045,.14]],
                              verticalTail=[[.96,0,.03,.22],[1.04,0,.30,.12]],
                              fuselage=[[-.45,.004],[-.3,.055],[0,.075],[.4,.055],[.8,.025],[1.15,.008]]))
