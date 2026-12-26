"""Left-arm calibration for two 6-axis IMUs (SciPy optimization).

World frame: +X forward, +Y anatomical LEFT, +Z up.
Each stationary pose supplies the observed Madgwick sensor->world quaternion
and a known *bone direction*.  A fixed sensor-frame bone axis b and a
session-specific gravity-axis heading correction gamma are estimated by
minimizing sum ||Rz(gamma) R(q_k) b - d_k||².

A 6-axis MPU6050 has NO independent heading reference.  The fitted gamma
aligns this SESSION'S IMU headings to the instructed poses; it is not a
compass or a permanent calibration.  Palm directions are human instructions,
not a measured third segment.
"""
from dataclasses import dataclass
import math

from scipy.optimize import differential_evolution

WORLD_DOWN = (0.0, 0.0, -1.0)
WORLD_LEFT = (0.0, 1.0, 0.0)
WORLD_FORWARD = (1.0, 0.0, 0.0)
WORLD_UP = (0.0, 0.0, 1.0)


@dataclass(frozen=True)
class CalibrationPose:
    title: str
    instruction: str
    upper_direction: tuple
    forearm_direction: tuple
    palm: str
    fit: bool = True


POSES = (
    CalibrationPose('1 / 5 — ARM DOWN',
        'Stand upright. LEFT arm and elbow straight down; wrist neutral.',
        WORLD_DOWN, WORLD_DOWN, 'Palm faces right thigh; thumb forward.'),
    CalibrationPose('2 / 5 — SIDEWAYS LEFT',
        'Straight LEFT arm extended horizontally to your LEFT.',
        WORLD_LEFT, WORLD_LEFT, 'Palm faces the floor; wrist straight.'),
    CalibrationPose('3 / 5 — FORWARD',
        'Straight LEFT arm points horizontally FORWARD.',
        WORLD_FORWARD, WORLD_FORWARD, 'Palm faces right; thumb points up.'),
    CalibrationPose('4 / 5 — OVERHEAD',
        'Straight LEFT arm vertically OVERHEAD (raise through forward).',
        WORLD_UP, WORLD_UP, 'Palm faces toward your head.'),
    CalibrationPose('5 / 5 — BENT ELBOW (FIT + CHECK)',
        'Upper arm DOWN, elbow 90°, forearm pointing FORWARD.',
        WORLD_DOWN, WORLD_FORWARD, 'Palm faces right; thumb points up.', True),
)


def dot(a, b):
    return sum(x*y for x,y in zip(a,b))


def norm(v):
    return math.sqrt(dot(v,v))


def unit(v):
    n=norm(v)
    if n < 1e-12:
        raise ValueError('Cannot normalize nearly zero vector')
    return tuple(x/n for x in v)


def qnorm(q):
    return unit(q)


def qconj(q):
    return (q[0],-q[1],-q[2],-q[3])


def qmul(a,b):
    w,x,y,z=a
    v,i,j,k=b
    return (w*v-x*i-y*j-z*k,
            w*i+x*v+y*k-z*j,
            w*j-x*k+y*v+z*i,
            w*k+x*j-y*i+z*v)


def qrotate(q,v):
    return qmul(qmul(q,(0.,*v)),qconj(q))[1:]


def qaverage(quats):
    """Signed normalized quaternion mean for a short near-static window."""
    if not quats:
        raise ValueError('No captured orientation samples')
    ref=qnorm(quats[0])
    aligned=[q if dot(q,ref)>=0 else tuple(-x for x in q) for q in quats]
    return qnorm(tuple(sum(q[i] for q in aligned) for i in range(4)))


def qangle_deg(a,b):
    c=min(1.,abs(dot(qnorm(a),qnorm(b))))
    return math.degrees(2*math.acos(c))


def direction_error_deg(a,b):
    return math.degrees(math.acos(max(-1.,min(1.,dot(unit(a),unit(b))))))


def rz(v, yaw):
    c,s=math.cos(yaw),math.sin(yaw)
    return (c*v[0]-s*v[1],s*v[0]+c*v[1],v[2])


@dataclass(frozen=True)
class FittedSensor:
    axis: tuple
    heading_rad: float
    rms_error_deg: float
    max_error_deg: float
    errors_deg: tuple

    def direction(self,q):
        return unit(rz(qrotate(q, self.axis), self.heading_rad))


def fit_sensor(quats, targets):
    """Estimate fixed sensor bone axis and world-up heading correction.

    Eliminates the bone axis analytically for each trial heading, then uses
    SciPy differential_evolution to optimize the remaining scalar globally.
    Requires scipy (pip install scipy).
    """
    if len(quats)!=len(targets) or len(quats)<3:
        raise ValueError('Three or more matched pose samples required')
    samples=list(zip([qnorm(q) for q in quats], [unit(t) for t in targets]))

    def axis_and_score(yaw):
        b=(0.,0.,0.)
        for q,d in samples:
            local=qrotate(qconj(q),rz(d,-yaw))
            b=tuple(b[i]+local[i] for i in range(3))
        return b,norm(b)

    # The objective is periodic and can have local extrema. A bounded
    # scalar minimizer alone is not guaranteed to find the global optimum.
    result = differential_evolution(
        lambda x: -axis_and_score(float(x[0]))[1],
        bounds=[(-math.pi, math.pi)],
        seed=42,              # Reproducible global search
        tol=1e-10,
        polish=True,          # Local refinement by SciPy
    )
    best_gamma = float(result.x[0])
    b_vec, best_score = axis_and_score(best_gamma)
    if best_score < 1e-6:
        raise ValueError('Inconsistent calibration orientations')
    b = unit(b_vec)
    errors=tuple(direction_error_deg(rz(qrotate(q,b),best_gamma),d)
                 for q,d in samples)
    return FittedSensor(b, (best_gamma+math.pi)%(2*math.pi)-math.pi,
                        math.sqrt(sum(e*e for e in errors)/len(errors)),
                        max(errors),errors)


def validate_bent_pose(upper_fit, lower_fit, upper_q, lower_q):
    du=upper_fit.direction(upper_q)
    df=lower_fit.direction(lower_q)
    return {
        'upper_error_deg':direction_error_deg(du,WORLD_DOWN),
        'forearm_error_deg':direction_error_deg(df,WORLD_FORWARD),
        'elbow_angle_deg':direction_error_deg(du,df),
    }
