"""Procedural left-arm surface for the Poor Man's IMU tracker.

Pure Python, no asset downloads, NumPy, OpenGL, or nonstandard packages.
Returns polygons in the same calibrated Z-up world frame as arm3d.py.
The upper arm and forearm follow their *measured directions*. A neutral
left hand is attached to the forearm. It is illustrative, NOT a measured
palm, wrist or finger pose, nor a clinical anatomical model.

Directions: shoulder -> elbow -> wrist -> fingers. In the calibration-down
pose the model's left-hand thumb points +X (forward) and palm faces -Y
(toward the right thigh); the hand then follows the forearm orientation.
"""
import math

# Warm neutral material: visually legible with the viewer's navy background.
SKIN = (211, 163, 128)
SKIN_JOINT = (199, 150, 119)
PALM = (217, 171, 140)
NAIL = (229, 193, 170)


def add(a, b):
    return tuple(x + y for x, y in zip(a, b))


def sub(a, b):
    return tuple(x - y for x, y in zip(a, b))


def mul(a, k):
    return tuple(x * k for x in a)


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def cross(a, b):
    return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])


def unit(v):
    m = math.sqrt(dot(v, v))
    return mul(v, 1/m) if m > 1e-10 else (0., 0., -1.)


def frame(axis, thumb):
    """Anatomically oriented right-handed cross-section (radial, palm, axis).

    The radial side points toward the thumb. The palm normal is
    cross(axis,radial), so for left arm DOWN, axis=-Z and radial=+X,
    the palm surface points toward -Y.
    """
    d = unit(axis)
    u = sub(thumb, mul(d, dot(thumb, d)))
    if dot(u,u) < 1e-7:
        ref = (1.,0.,0.) if abs(d[0]) < .85 else (0.,1.,0.)
        u = sub(ref, mul(d,dot(ref,d)))
    u=unit(u)
    v=unit(cross(d,u))
    return d,u,v


def rings_mesh(start, axis, radial, profiles, color=SKIN, sides=16):
    """Smoothed tapered (sometimes elliptical) ring mesh; profiles have
    (distance_along_axis, radial_half_width, palm_half_depth, x_center, y_center).
    """
    d,u,v=frame(axis, radial)
    rings=[]
    for z, rx, ry, xc, yc in profiles:
        center=add(start,add(mul(d,z),add(mul(u,xc),mul(v,yc))))
        ring=[]
        for i in range(sides):
            angle=2*math.pi*i/sides
            ring.append(add(center,add(mul(u,rx*math.cos(angle)),
                                       mul(v,ry*math.sin(angle)))))
        rings.append(ring)
    faces=[]
    for k in range(len(rings)-1):
        for i in range(sides):
            j=(i+1)%sides
            faces.append(((rings[k][i],rings[k][j],rings[k+1][j],rings[k+1][i]),color))
    # Closure caps face toward / away from the segment axis.
    faces.append((tuple(reversed(rings[0])), color))
    faces.append((tuple(rings[-1]), color))
    return faces


def ellipsoid(center, axis, radial, rx, ry, rz, color=SKIN, sides=14, levels=10):
    """Single rounded solid, with poles along axis."""
    prof=[]
    for k in range(levels+1):
        a=-math.pi/2+math.pi*k/levels
        z=rz*math.sin(a)
        r=max(.0012,math.cos(a))
        prof.append((z,rx*r,ry*r,0.,0.))
    return rings_mesh(center,axis,radial,prof,color,sides)


def tube_path(points, widths, color, sides=9):
    """Low polygon anatomically rounded finger/ thumb, continuous centerline.

    Points specify the finger axis at knuckle, mid-segment and fingertip.
    """
    if len(points)!=len(widths) or len(points)<2:
        raise ValueError('tube_path requires matched points and widths')
    prof=[]
    # Tube follows polyline, uses tangent for each ring, frame is continuous
    last_u=None
    rings=[]
    for i,p in enumerate(points):
        before=points[max(0,i-1)]
        after=points[min(i+1,len(points)-1)]
        d=unit(sub(after,before))
        ref=last_u if last_u is not None else ((1,0,0) if abs(d[0])<.8 else (0,1,0))
        d,u,v=frame(d,ref)
        last_u=u
        ring=[]
        for k in range(sides):
            a=2*math.pi*k/sides
            r=mul(add(mul(u,math.cos(a)),mul(v,math.sin(a))), widths[i])
            ring.append(add(p,r))
        rings.append(ring)
    faces=[]
    for k in range(len(rings)-1):
        for i in range(sides):
            j=(i+1)%sides
            faces.append(((rings[k][i],rings[k][j],rings[k+1][j],rings[k+1][i]),color))
    faces.append((tuple(reversed(rings[0])),color))
    faces.append((tuple(rings[-1]),color))
    return faces


def build_human_arm(shoulder, elbow, wrist, thumb_world, upper_length, forearm_length):
    """Build shaded left arm (skin, elbow, neutral hand, fingers).

    Generated geometry is tethered to upper and forearm joint locations.
    The hand uses a neutral orientation that follows the forearm's
    available IMU rotational estimate; independent wrist/finger motion
    is NOT measured with the two-IMU system.
    """
    if upper_length<=0 or forearm_length<=0:
        raise ValueError('Segment lengths must be positive')
    du=unit(sub(elbow,shoulder))
    df,ur,vr=frame(sub(wrist,elbow),thumb_world)
    # Upper arm: robust cross-sectional orientation even when elbow flexes.
    _, uu, vu=frame(du,ur)
    # Radii track user's measured limb lengths without presuming exact girth.
    ru=max(.017,min(.060,upper_length*.140))
    rf=max(.016,min(.049,forearm_length*.144))
    faces=[]
    upper_shape=[(0.,.80,.82),(.06,1.02,1.02),(.17,1.12,1.05),
                 (.36,1.20,1.13),(.52,1.12,1.02),(.70,.94,.90),
                 (.88,.79,.78),(1.0,.70,.73)]
    prof_u=[(upper_length*t,ru*rx,ru*ry,0.,0.) for t,rx,ry in upper_shape]
    faces += rings_mesh(shoulder,du,uu,prof_u,SKIN,18)
    # Shoulder cap & elbow transition: overlapping forms hide geometric joints.
    faces += ellipsoid(add(shoulder,mul(du,upper_length*.035)),du,uu,
                       ru*.96,ru*.94,ru*1.22,SKIN,16,10)
    faces += ellipsoid(elbow,du,uu,ru*.73,ru*.74,ru*.80,SKIN_JOINT,16,10)
    fore_shape=[(0.,.76,.82),(.07,1.02,1.0),(.21,1.18,1.08),
                (.38,1.10,1.04),(.57,.95,.96),(.79,.77,.82),
                (.94,.63,.69),(1.0,.62,.67)]
    prof_f=[(forearm_length*t,rf*rx,rf*ry,0.,0.) for t,rx,ry in fore_shape]
    faces += rings_mesh(elbow,df,ur,prof_f,SKIN,18)
    # Smooth wrist blending; larger than a mechanical pin joint.
    wrist_rad=rf*.63
    faces += ellipsoid(wrist,df,ur,wrist_rad*.99,wrist_rad*.85,wrist_rad*1.08,SKIN,14,8)
    # Hand geometry, scaled to the forearm. A neutral hand with individually
    # modeled thumb/fingers, NOT finger tracking or a separate hand IMU.
    hand_scale=min(1.24,max(.75,forearm_length/.29))
    hand_length=.102*hand_scale
    palm_width=.039*hand_scale
    palm_depth=.014*hand_scale
    hand_shape=[(0.,.58,.95),(.14,.82,1.02),(.36,1.03,1.06),
                (.60,1.0,.96),(.85,.95,.82),(1.0,.85,.72)]
    prof_h=[(hand_length*t,palm_width*rx,palm_depth*ry,0.,0.)
            for t,rx,ry in hand_shape]
    faces += rings_mesh(wrist,df,ur,prof_h,PALM,22)
    # Soft knuckle bumps + independent four fingers.
    finger_specs=[(.68, .071, .0090),(.22,.078,.0092),(-.22,.072,.0086),(-.69,.058,.0078)]
    # Arrangement +radial = left hand thumb/index side; thumb extends radially.
    for offset,length,rad in finger_specs:
        x=offset*palm_width*hand_scale*.90
        length*=hand_scale
        p0=add(wrist,add(mul(df,hand_length*.96),mul(ur,x)))
        p1=add(p0,add(mul(df,length*.37),mul(vr,-.0015*hand_scale)))
        p2=add(p0,add(mul(df,length*.76),mul(vr,-.0040*hand_scale)))
        p3=add(p0,add(mul(df,length),mul(vr,-.0060*hand_scale)))
        faces += tube_path((p0,p1,p2,p3),
                           (rad*1.12*hand_scale,rad*hand_scale,
                            rad*.82*hand_scale,rad*.34*hand_scale),SKIN,10)
        # Rounded fingertips, with small pale nails on the dorsal surface.
        faces += ellipsoid(p3,df,ur,rad*.44*hand_scale,
                           rad*.42*hand_scale,rad*.58*hand_scale,SKIN,10,6)
        dorsal=mul(vr,-1.)
        nail_center=add(p3,add(mul(df,-rad*.42*hand_scale),
                              mul(dorsal,rad*.54*hand_scale)))
        fingerside=mul(ur,rad*.47*hand_scale)
        fingertip=mul(df,rad*.42*hand_scale)
        faces.append(((add(nail_center,add(fingerside,fingertip)),
                       add(nail_center,add(mul(fingerside,-1),fingertip)),
                       add(nail_center,sub(mul(fingerside,-1),fingertip)),
                       add(nail_center,sub(fingerside,fingertip))),NAIL))
    thumb_rad=.012*hand_scale
    b=add(wrist,add(mul(df,hand_length*.36),mul(ur,palm_width*.86)))
    t1=add(b,add(mul(df,.020*hand_scale),mul(ur,.027*hand_scale)))
    t2=add(t1,add(mul(df,.027*hand_scale),mul(ur,.020*hand_scale)))
    t3=add(t2,add(mul(df,.020*hand_scale),mul(ur,.002*hand_scale)))
    faces += tube_path((b,t1,t2,t3),(thumb_rad*1.25,thumb_rad,
                                         thumb_rad*.84,thumb_rad*.26),SKIN,11)
    faces += ellipsoid(t3,df,ur,thumb_rad*.40,thumb_rad*.42,thumb_rad*.52,SKIN,10,6)
    return faces
