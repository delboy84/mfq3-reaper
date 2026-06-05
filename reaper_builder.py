#!/usr/bin/env python3
"""
MQ-9 REAPER DRONE Builder for MFQ3 (Quake 3 mod)
Generates 10 .md3 files + 10 .tga textures for a modern military UAV.

Based on warsub_builder.py with the CRITICAL 64-byte surface name fix.
  - Surface name field is 64 bytes (MAX_QPATH), not 32
  - Surface header struct uses '<4s64s' not '<4s32s'
  - Surface header size = 108 bytes (4+64+10*4), not 76
  - Shader name is 64 bytes

Orientation: Bow +X, Up +Z, Left +Y (right-handed X-forward)
Fuselage centred on origin.

plane_tags scheme from cg_vehicledraw.c:
  "<no tag>",     // plane body (index 0)
  "tag_controls", // controls (index 1)
  "tag_cockpit",  // cockpit (index 2)
  "tag_gear",     // gear (index 3)
  "tag_breaks",   // brakes (index 4)
  "tag_bay",      // bay (index 5)
  "tag_wingL",    // wing left (index 6)
  "tag_wingR",    // wing right (index 7)
  "tag_special",  // special (index 8)
  "tag_prop1"     // prop (index 9)

MQ-9 Reaper characteristics:
  - Long slender fuselage (~36 ft / ~11m)
  - VERY long wings (~66 ft / ~20m wingspan) - high aspect ratio
  - V-tail (inverted V) at rear
  - Pusher propeller (rear-mounted engine)
  - FLIR/EO sensor ball under the nose
  - Ventral hardpoints for Hellfire missiles & GBUs
  - Light grey / white overall, black sensor dome
"""
import struct
import math
import os

# ── MD3 constants ──────────────────────────────────────────────────────────
MD3_MAGIC = b'IDP3'
MD3_VERSION = 15
MAX_QPATH = 64          # Q3 engine limit
SURF_HDR_SIZE = 108     # 4(id)+64(name)+4(flags)+10*4(ints) = 108
MD3_HDR_SIZE = 108      # 4+4+64+7*4 = 108

OUTPUT_DIR = os.path.dirname(os.path.abspath(__file__))

# ── Reaper dimensions (game units) ─────────────────────────────────────────
# Fuselage length ~450 units, wingspan ~900 units (Reapers have VERY long wings)
FUSELAGE_LENGTH = 450.0
FUSELAGE_HALF_LEN = 225.0     # from centre to nose / tail
FUSELAGE_WIDTH = 30.0         # half-beam (Y)
FUSELAGE_HEIGHT = 22.0        # half-height (Z)
NOSE_X = 225.0                # bow tip
TAIL_X = -225.0               # stern tip
WING_SPAN_HALF = 450.0        # half-wingspan (Y)
WING_ROOT_X = 30.0            # wing root leading edge
WING_TIP_CHORD = 25.0         # wing tip chord
WING_ROOT_CHORD = 80.0        # wing root chord
WING_THICKNESS = 4.0          # wing half-thickness
VTAIL_SPAN = 60.0             # V-tail tip offset
VTAIL_HEIGHT = 70.0           # V-tail height
ENGINE_NACELLE_R = 18.0       # engine nacelle radius

SEGS = 16  # cross-section segments


# ── Geometry helpers ───────────────────────────────────────────────────────

def encode_normal(nx, ny, nz):
    nz = max(-1.0, min(1.0, nz))
    lat = int(round(math.acos(nz) / math.pi * 255)) & 0xFF
    lon = int(round((math.atan2(ny, nx) / (2 * math.pi)) % 1.0 * 255)) & 0xFF
    return struct.pack('<BB', lat, lon)


def make_box_faces(cx, cy, cz, sx, sy, sz):
    """Axis-aligned box centred at (cx,cy,cz) with half-sizes sx,sy,sz."""
    verts, norms, tcs, tris = [], [], [], []
    faces = [
        ((0,0,1),  [(cx-sx,cy-sy,cz+sz),(cx+sx,cy-sy,cz+sz),(cx+sx,cy+sy,cz+sz),(cx-sx,cy+sy,cz+sz)]),
        ((0,0,-1), [(cx+sx,cy-sy,cz-sz),(cx-sx,cy-sy,cz-sz),(cx-sx,cy+sy,cz-sz),(cx+sx,cy+sy,cz-sz)]),
        ((1,0,0),  [(cx+sx,cy-sy,cz+sz),(cx+sx,cy-sy,cz-sz),(cx+sx,cy+sy,cz-sz),(cx+sx,cy+sy,cz+sz)]),
        ((-1,0,0), [(cx-sx,cy-sy,cz-sz),(cx-sx,cy-sy,cz+sz),(cx-sx,cy+sy,cz+sz),(cx-sx,cy+sy,cz-sz)]),
        ((0,1,0),  [(cx-sx,cy+sy,cz+sz),(cx+sx,cy+sy,cz+sz),(cx+sx,cy+sy,cz-sz),(cx-sx,cy+sy,cz-sz)]),
        ((0,-1,0), [(cx-sx,cy-sy,cz-sz),(cx+sx,cy-sy,cz-sz),(cx+sx,cy-sy,cz+sz),(cx-sx,cy-sy,cz+sz)]),
    ]
    tc4 = [(0,1),(1,1),(1,0),(0,0)]
    base = 0
    for n, fvs in faces:
        for vi, v in enumerate(fvs):
            verts.append(v); norms.append(n); tcs.append(tc4[vi])
        tris.append((base, base+1, base+2))
        tris.append((base, base+2, base+3))
        base += 4
    return verts, norms, tcs, tris


def make_cylinder_faces(cx, cy, cz_bot, cz_top, r, segs=8, caps=True):
    verts, norms, tcs, tris = [], [], [], []
    for i in range(segs):
        a1 = 2*math.pi*i/segs; a2 = 2*math.pi*(i+1)/segs
        n1 = (math.cos(a1), math.sin(a1)); n2 = (math.cos(a2), math.sin(a2))
        x1,y1 = cx+r*n1[0], cy+r*n1[1]; x2,y2 = cx+r*n2[0], cy+r*n2[1]
        u1 = i/segs; u2 = (i+1)/segs
        vi = len(verts)
        for v,n,tc in [
            ((x1,y1,cz_bot),(n1[0],n1[1],0),(u1,1)),
            ((x1,y1,cz_top),(n1[0],n1[1],0),(u1,0)),
            ((x2,y2,cz_top),(n2[0],n2[1],0),(u2,0)),
            ((x2,y2,cz_bot),(n2[0],n2[1],0),(u2,1)),
        ]:
            verts.append(v); norms.append(n); tcs.append(tc)
        tris.append((vi,vi+1,vi+2)); tris.append((vi,vi+2,vi+3))
    if caps:
        for cz, ndir in [(cz_top, (0,0,1)), (cz_bot, (0,0,-1))]:
            cc = len(verts)
            verts.append((cx,cy,cz)); norms.append(ndir); tcs.append((0.5,0.5))
            for i in range(segs):
                a = 2*math.pi*i/segs
                verts.append((cx+r*math.cos(a), cy+r*math.sin(a), cz))
                norms.append(ndir); tcs.append((0.5+0.5*math.cos(a), 0.5+0.5*math.sin(a)))
            for i in range(segs):
                if ndir[2] > 0:
                    tris.append((cc, cc+1+(i+1)%segs, cc+1+i))
                else:
                    tris.append((cc, cc+1+i, cc+1+(i+1)%segs))
    return verts, norms, tcs, tris


def make_cylinder_along_x(cx_start, cx_end, cy, cz, r, segs=8, caps=True):
    """Cylinder along X axis from cx_start to cx_end."""
    verts, norms, tcs, tris = [], [], [], []
    for i in range(segs):
        a1 = 2*math.pi*i/segs; a2 = 2*math.pi*(i+1)/segs
        ny1, nz1 = math.cos(a1), math.sin(a1)
        ny2, nz2 = math.cos(a2), math.sin(a2)
        u1 = i/segs; u2 = (i+1)/segs
        vi = len(verts)
        for v,n,tc in [
            ((cx_start, cy+r*ny1, cz+r*nz1),(0,ny1,nz1),(0,u1)),
            ((cx_end,   cy+r*ny1, cz+r*nz1),(0,ny1,nz1),(1,u1)),
            ((cx_end,   cy+r*ny2, cz+r*nz2),(0,ny2,nz2),(1,u2)),
            ((cx_start, cy+r*ny2, cz+r*nz2),(0,ny2,nz2),(0,u2)),
        ]:
            verts.append(v); norms.append(n); tcs.append(tc)
        tris.append((vi,vi+1,vi+2)); tris.append((vi,vi+2,vi+3))
    if caps:
        for cx, xnorm in [(cx_start, (-1,0,0)), (cx_end, (1,0,0))]:
            cc = len(verts)
            verts.append((cx, cy, cz)); norms.append(xnorm); tcs.append((0.5,0.5))
            for i in range(segs):
                a = 2*math.pi*i/segs
                verts.append((cx, cy+r*math.cos(a), cz+r*math.sin(a)))
                norms.append(xnorm); tcs.append((0.5+0.5*math.cos(a), 0.5+0.5*math.sin(a)))
            for i in range(segs):
                if xnorm[0] > 0:
                    tris.append((cc, cc+1+i, cc+1+(i+1)%segs))
                else:
                    tris.append((cc, cc+1+(i+1)%segs, cc+1+i))
    return verts, norms, tcs, tris


def make_sphere_faces(cx, cy, cz, r, slices=10, stacks=6):
    """UV sphere."""
    verts, norms, tcs, tris = [], [], [], []
    for j in range(stacks+1):
        phi = math.pi * j / stacks
        for i in range(slices+1):
            theta = 2*math.pi * i / slices
            nx = math.sin(phi)*math.cos(theta)
            ny = math.sin(phi)*math.sin(theta)
            nz = math.cos(phi)
            verts.append((cx+r*nx, cy+r*ny, cz+r*nz))
            norms.append((nx,ny,nz))
            tcs.append((i/slices, j/stacks))
    for j in range(stacks):
        for i in range(slices):
            a = j*(slices+1)+i
            b = a+1
            c = a+slices+1
            d = c+1
            tris.append((a,c,b))
            tris.append((b,c,d))
    return verts, norms, tcs, tris


def make_disc(cx, cy, cz, r, segs=12, normal=(0,0,1)):
    """Flat disc (circle) at given position."""
    verts, norms, tcs, tris = [], [], [], []
    verts.append((cx,cy,cz)); norms.append(normal); tcs.append((0.5,0.5))
    for i in range(segs):
        a = 2*math.pi*i/segs
        verts.append((cx+r*math.cos(a), cy+r*math.sin(a), cz))
        norms.append(normal)
        tcs.append((0.5+0.5*math.cos(a), 0.5+0.5*math.sin(a)))
    for i in range(segs):
        if normal[2] >= 0:
            tris.append((0, 1+i, 1+(i+1)%segs))
        else:
            tris.append((0, 1+(i+1)%segs, 1+i))
    return verts, norms, tcs, tris


def loft_shape(profiles, segs=16):
    """Loft a shape from a list of (x, ry, rz) profiles.
    profiles = [(x, ry, rz), ...] from bow to stern.
    Returns verts, norms, tcs, tris."""
    verts, norms, tcs, tris = [], [], [], []
    n_profiles = len(profiles)
    for pi, (px, pry, prz) in enumerate(profiles):
        for i in range(segs+1):
            a = 2*math.pi*i/segs
            ny = math.cos(a); nz = math.sin(a)
            verts.append((px, pry*ny, prz*nz))
            norms.append((0, ny, nz))
            tcs.append((pi/(n_profiles-1), i/segs))
    for pi in range(n_profiles-1):
        for i in range(segs):
            a = pi*(segs+1)+i
            b = a+1
            c = a+segs+1
            d = c+1
            tris.append((a,c,b))
            tris.append((b,c,d))
    return verts, norms, tcs, tris


def merge_geometry(*geos):
    av, an, at, atr = [], [], [], []
    off = 0
    for v,n,t,tr in geos:
        av.extend(v); an.extend(n); at.extend(t)
        atr.extend((a+off,b+off,c+off) for a,b,c in tr)
        off += len(v)
    return av, an, at, atr


def make_airfoil_wing(root_x, tip_x, root_y, tip_y, root_chord, tip_chord,
                       root_thick, tip_thick, segs_span=12, segs_chord=8,
                       dihedral_angle=0, sweep_angle=0, washout=0):
    """Build a tapered wing with airfoil-like cross-section.
    
    root_x: X position of root leading edge
    tip_x: X position of tip leading edge
    root_y: Y position of root
    tip_y: Y position of tip
    root_chord: chord at root
    tip_chord: chord at root
    root_thick: half-thickness at root
    tip_thick: half-thickness at tip
    dihedral_angle: upward angle in radians
    sweep_angle: sweep back angle in radians
    washout: twist angle in radians (negative = leading edge down at tip)
    """
    verts, norms, tcs, tris = [], [], [], []
    
    # Build span-wise stations
    n_span = segs_span + 1
    n_chord = segs_chord + 1
    
    for si in range(n_span):
        t = si / segs_span  # 0 = root, 1 = tip
        
        # Interpolate position
        y = root_y + (tip_y - root_y) * t
        x_le = root_x + (tip_x - root_x) * t  # leading edge X
        chord = root_chord + (tip_chord - root_chord) * t
        thick = root_thick + (tip_thick - root_thick) * t
        twist = washout * t
        
        # Dihedral: shift Z based on span distance
        span_dist = abs(tip_y - root_y) * t
        z_base = span_dist * math.tan(dihedral_angle)
        
        # Generate cross-section (airfoil-like ellipse)
        for ci in range(n_chord):
            ct = ci / segs_chord  # 0 = leading edge, 1 = trailing edge
            
            # Chord position
            x = x_le + chord * ct
            
            # Airfoil thickness distribution (NACA-like)
            # Maximum thickness at ~30% chord
            if ct < 0.3:
                # Forward section - rapidly increasing thickness
                thick_frac = math.sqrt(ct / 0.3) * 1.0
            else:
                # Aft section - gradually decreasing
                thick_frac = 1.0 - ((ct - 0.3) / 0.7) ** 0.8
            
            # Upper surface
            z_up = z_base + thick * thick_frac
            # Lower surface
            z_down = z_base - thick * thick_frac * 0.6  # flatter bottom
            
            # Add both upper and lower
            # Upper
            verts.append((x, y, z_up))
            norms.append((0, 0, 1))
            tcs.append((ct, t))
            # Lower
            verts.append((x, y, z_down))
            norms.append((0, 0, -1))
            tcs.append((ct, t))
    
    # Generate triangles
    for si in range(segs_span):
        for ci in range(segs_chord):
            # 4 vertices per quad: upper-left, lower-left, upper-right, lower-right
            stride = (segs_chord + 1) * 2
            ul = si * stride + ci * 2       # upper left
            ll = ul + 1                      # lower left
            ur = (si + 1) * stride + ci * 2  # upper right
            lr = ur + 1                       # lower right
            
            # Upper surface triangle
            tris.append((ul, ur, ul + 2))  # need to use proper connectivity
            
    # Actually let me redo this more carefully with a simpler approach
    verts, norms, tcs, tris = [], [], [], []
    
    for si in range(n_span):
        t = si / segs_span
        y = root_y + (tip_y - root_y) * t
        x_le = root_x + (tip_x - root_x) * t
        chord = root_chord + (tip_chord - root_chord) * t
        thick = root_thick + (tip_thick - root_thick) * t
        span_dist = abs(tip_y - root_y) * t
        z_base = span_dist * math.tan(dihedral_angle)
        
        for ci in range(n_chord):
            ct = ci / segs_chord
            x = x_le + chord * ct
            
            if ct < 0.3:
                thick_frac = math.sqrt(ct / 0.3)
            else:
                thick_frac = (1.0 - (ct - 0.3) / 0.7) ** 0.8
            
            z_up = z_base + thick * thick_frac
            z_down = z_base - thick * thick_frac * 0.6
            
            verts.append((x, y, z_up))
            norms.append((0, 0, 1))
            tcs.append((ct, t))
            
            verts.append((x, y, z_down))
            norms.append((0, 0, -1))
            tcs.append((ct, t))
    
    # Triangulate: each span station has n_chord*2 vertices
    stride = n_chord * 2
    for si in range(segs_span):
        for ci in range(segs_chord):
            # Upper surface quad
            ul = si * stride + ci * 2
            ur = (si + 1) * stride + ci * 2
            ul_next = si * stride + (ci + 1) * 2
            ur_next = (si + 1) * stride + (ci + 1) * 2
            
            tris.append((ul, ur, ul_next))
            tris.append((ul_next, ur, ur_next))
            
            # Lower surface quad
            ll = si * stride + ci * 2 + 1
            lr = (si + 1) * stride + ci * 2 + 1
            ll_next = si * stride + (ci + 1) * 2 + 1
            lr_next = (si + 1) * stride + (ci + 1) * 2 + 1
            
            tris.append((ll, ll_next, lr))
            tris.append((ll_next, lr_next, lr))
    
    return verts, norms, tcs, tris


# ── MD3 builder (FIXED: 64-byte names) ──────────────────────────────────────

def build_md3(surfaces_data, tags_data, num_frames=1, model_name=b'reaper'):
    """Build an MD3 binary blob.
    
    surfaces_data: [(name, shader_name, verts, norms, tcs, tris), ...]
    tags_data: [(tag_name, origin_tuple3, axis_3x3), ...]
    
    FIXED: surface name field = 64 bytes (MAX_QPATH), not 32
           shader name field = 64 bytes
           surface header = 108 bytes (4+64+10*4)
    """
    num_surfaces = len(surfaces_data)
    num_tags = len(tags_data)
    
    # ── Frame data ──
    all_verts = []
    for _, _, verts, _, _, _ in surfaces_data:
        all_verts.extend(verts)
    if not all_verts:
        all_verts = [(0,0,0)]
    min_b = [min(v[i] for v in all_verts) for i in range(3)]
    max_b = [max(v[i] for v in all_verts) for i in range(3)]
    origin = [(min_b[i]+max_b[i])/2 for i in range(3)]
    radius = max(math.sqrt(sum((v[j]-origin[j])**2 for j in range(3))) for v in all_verts)
    
    frame_data = b''
    for fi in range(num_frames):
        frame_data += struct.pack('<3f', *min_b)
        frame_data += struct.pack('<3f', *max_b)
        frame_data += struct.pack('<3f', *origin)
        frame_data += struct.pack('<f', radius)
        fname = f'frame{fi+1}'.encode('ascii')[:16].ljust(16, b'\x00')
        frame_data += fname
    
    # ── Tag data ──
    tag_data = b''
    for tag_name, tag_origin, tag_axis in tags_data:
        tag_data += tag_name.encode('ascii')[:64].ljust(64, b'\x00')
        tag_data += struct.pack('<3f', *tag_origin)
        for row in tag_axis:
            tag_data += struct.pack('<3f', *row)
    full_tag_data = b''
    for fi in range(num_frames):
        full_tag_data += tag_data
    
    # ── Surface data ──
    surface_blobs = []
    for name, shader_name, verts, norms, tcs, tris in surfaces_data:
        nv = len(verts)
        nt = len(tris)
        
        tri_d = b''.join(struct.pack('<3I', *t) for t in tris)
        
        sh_name = shader_name.encode('ascii')[:64].ljust(64, b'\x00')
        sh_d = struct.pack('<64sI', sh_name, 0)
        
        tc_d = b''.join(struct.pack('<2f', u, v) for u, v in tcs)
        
        vt_d = b''
        for i in range(nv):
            x, y, z = verts[i]
            nx, ny, nz = norms[i]
            vt_d += struct.pack('<hhh',
                max(-32768, min(32767, int(round(x*64)))),
                max(-32768, min(32767, int(round(y*64)))),
                max(-32768, min(32767, int(round(z*64)))))
            vt_d += encode_normal(nx, ny, nz)
        full_vt_d = vt_d * num_frames
        
        ofs_tris = SURF_HDR_SIZE
        ofs_shaders = ofs_tris + len(tri_d)
        ofs_texcoords = ofs_shaders + len(sh_d)
        ofs_verts = ofs_texcoords + len(tc_d)
        ofs_end = ofs_verts + len(full_vt_d)
        
        surf_name_padded = name.encode('ascii')[:64].ljust(64, b'\x00')
        
        s = struct.pack('<4s64sIIIIIIIIII',
            MD3_MAGIC,
            surf_name_padded,
            0,
            num_frames,
            1,
            nv,
            nt,
            ofs_tris,
            ofs_shaders,
            ofs_texcoords,
            ofs_verts,
            ofs_end)
        
        s += tri_d + sh_d + tc_d + full_vt_d
        surface_blobs.append(s)
    
    # ── Main header ──
    ofs_frames = MD3_HDR_SIZE
    ofs_tags = ofs_frames + len(frame_data)
    ofs_surfaces = ofs_tags + len(full_tag_data)
    ofs_end = ofs_surfaces + sum(len(sb) for sb in surface_blobs)
    
    model_name_padded = model_name[:64].ljust(64, b'\x00')
    
    hdr = struct.pack('<4si64sIIIIIIIII',
        MD3_MAGIC,
        MD3_VERSION,
        model_name_padded,
        0,
        num_frames,
        num_tags,
        num_surfaces,
        0,
        ofs_frames,
        ofs_tags,
        ofs_surfaces,
        ofs_end)
    
    return hdr + frame_data + full_tag_data + b''.join(surface_blobs)


# ── Reaper geometry generators ──────────────────────────────────────────────

def make_reaper_body():
    """Build the main Reaper UAV fuselage with V-tail and engine nacelle."""
    # ── Main fuselage via loft ──
    # MQ-9: long slender body, bulbous nose for sensors, tapers to tail
    profiles = [
        # Nose - bulbous FLIR housing
        (NOSE_X + 10, 2, 2),      # nose tip
        (NOSE_X,      12, 12),     # sensor ball start
        (NOSE_X - 10, 18, 18),     # sensor ball max
        (NOSE_X - 25, 18, 18),     # sensor ball
        (NOSE_X - 40, 20, 16),     # transition to fuselage
        # Forward fuselage
        (NOSE_X - 60, 24, 18),
        (NOSE_X - 90, 26, 20),
        (NOSE_X - 120, 28, 22),
        # Mid fuselage (wider for avionics/fuel)
        (NOSE_X - 150, FUSELAGE_WIDTH, FUSELAGE_HEIGHT),
        (0, FUSELAGE_WIDTH, FUSELAGE_HEIGHT),           # centre
        (-50, FUSELAGE_WIDTH, FUSELAGE_HEIGHT),
        # Aft fuselage taper
        (-100, 26, 20),
        (-140, 22, 18),
        (-170, 18, 16),
        (-200, 14, 14),
        # Tail section
        (-210, 12, 12),
        (-220, 10, 10),
        (-225, 8, 8),           # tail end
    ]
    
    hull_v, hull_n, hull_t, hull_tr = loft_shape(profiles, segs=SEGS)
    
    # ── Engine nacelle (pusher prop) - sits on top of aft fuselage ──
    nacelle_x_start = -160
    nacelle_x_end = -210
    nacelle_r = ENGINE_NACELLE_R
    nacelle_z = FUSELAGE_HEIGHT + 8  # above the fuselage
    
    nacelle_v, nacelle_n, nacelle_t, nacelle_tr = make_cylinder_along_x(
        nacelle_x_start, nacelle_x_end, 0, nacelle_z, nacelle_r, segs=12, caps=True)
    
    # Nacelle intake (front ring)
    intake_v, intake_n, intake_t, intake_tr = make_cylinder_along_x(
        nacelle_x_start, nacelle_x_start + 5, 0, nacelle_z, nacelle_r + 3, segs=12, caps=True)
    
    # ── V-tail (inverted V) - two fins angled downward ──
    # The MQ-9 has an inverted V-tail: two fins angle outward and downward
    vtail_v, vtail_n, vtail_t, vtail_tr = [], [], [], []
    
    # Each fin is a flat trapezoidal shape
    vtail_root_x = -190
    vtail_tip_x = -225
    vtail_root_y = 0
    vtail_span = 45  # Y offset at tip
    vtail_root_z = FUSELAGE_HEIGHT + 5  # above fuselage
    vtail_tip_z = -15   # below fuselage centerline (inverted V)
    vtail_root_chord = 50
    vtail_tip_chord = 20
    vtail_thick = 2.5
    
    for side in [1, -1]:  # left and right
        base = len(vtail_v)
        n_chord_pts = 6
        n_span_pts = 8
        
        for si in range(n_span_pts + 1):
            t = si / n_span_pts
            y = vtail_root_y + side * vtail_span * t
            z = vtail_root_z + (vtail_tip_z - vtail_root_z) * t
            chord = vtail_root_chord + (vtail_tip_chord - vtail_root_chord) * t
            
            for ci in range(n_chord_pts + 1):
                ct = ci / n_chord_pts
                x = vtail_root_x - chord * ct  # sweep backward
                
                # Upper and lower surface
                for z_off in [vtail_thick, -vtail_thick]:
                    vtail_v.append((x, y, z + z_off))
                    # Normal points outward from fin surface
                    # For side > 0 (left fin), normals point left; for side < 0, right
                    ny_norm = side * 0.3 if z_off > 0 else -side * 0.3
                    nz_norm = 0.3 if z_off > 0 else -0.3
                    ln = math.sqrt(ny_norm**2 + nz_norm**2) or 1
                    vtail_n.append((0, ny_norm/ln, nz_norm/ln))
                    vtail_t.append((ct, t))
        
        # Triangulate
        stride = (n_chord_pts + 1) * 2
        for si in range(n_span_pts):
            for ci in range(n_chord_pts):
                ul = base + si * stride + ci * 2
                ur = base + (si + 1) * stride + ci * 2
                ul_next = base + si * stride + (ci + 1) * 2
                ur_next = base + (si + 1) * stride + (ci + 1) * 2
                
                # Upper surface
                vtail_tr.append((ul, ur, ul_next))
                vtail_tr.append((ul_next, ur, ur_next))
                # Lower surface
                ll = ul + 1; lr = ur + 1; ll_next = ul_next + 1; lr_next = ur_next + 1
                vtail_tr.append((ll, ll_next, lr))
                vtail_tr.append((ll_next, lr_next, lr))
    
    # ── Ventral hardpoint rails (weapon pylons under wings) ──
    pylon_v, pylon_n, pylon_t, pylon_tr = [], [], [], []
    # 4 hardpoints under each wing
    for py in [80, 160, 240, 320]:  # Y positions
        for side in [1, -1]:
            y_pos = side * py
            pylon = make_box_faces(20, y_pos, -FUSELAGE_HEIGHT - 8, 6, 4, 8)
            pylon_v.extend(pylon[0]); pylon_n.extend(pylon[1])
            pylon_t.extend(pylon[2]); pylon_tr.extend(pylon[3])
    
    # ── Wing root fairing (blended body-to-wing transition) ──
    fairing_v, fairing_n, fairing_t, fairing_tr = [], [], [], []
    # Small box on each side of fuselage where wing meets
    for side in [1, -1]:
        fairing = make_box_faces(30, side * FUSELAGE_WIDTH, 0, 50, 10, FUSELAGE_HEIGHT)
        fairing_v.extend(fairing[0]); fairing_n.extend(fairing[1])
        fairing_t.extend(fairing[2]); fairing_tr.extend(fairing[3])
    
    # ── Antenna dome (small bump on top of fuselage forward) ──
    ant_v, ant_n, ant_t, ant_tr = make_sphere_faces(120, 0, FUSELAGE_HEIGHT + 5, 8, slices=8, stacks=4)
    
    # ── Merge all body geometry ──
    all_v, all_n, all_t, all_tr = merge_geometry(
        (hull_v, hull_n, hull_t, hull_tr),
        (nacelle_v, nacelle_n, nacelle_t, nacelle_tr),
        (intake_v, intake_n, intake_t, intake_tr),
        (vtail_v, vtail_n, vtail_t, vtail_tr),
        (pylon_v, pylon_n, pylon_t, pylon_tr),
        (fairing_v, fairing_n, fairing_t, fairing_tr),
        (ant_v, ant_n, ant_t, ant_tr),
    )
    
    return all_v, all_n, all_t, all_tr


def make_reaper_ctrl():
    """Control surfaces: ailerons on wings + elevators on V-tail."""
    verts, norms, tcs, tris = [], [], [], []
    
    # Ailerons - thin strips near wing tips
    for side in [1, -1]:
        y_pos = side * 350
        # Aileron strip
        ail = make_box_faces(-20, y_pos, 0, 30, 50, 2)
        verts.extend(ail[0]); norms.extend(ail[1])
        tcs.extend(ail[2]); tris.extend(ail[3])
    
    # Elevator strips on V-tail
    for side in [1, -1]:
        y_base = side * 20
        z_base = FUSELAGE_HEIGHT * (0.5 if side > 0 else 0.5)
        # Elevator: thin strip at trailing edge of each V-tail fin
        elev = make_box_faces(-215, y_base, z_base - 10, 8, 15, 2)
        verts.extend(elev[0]); norms.extend(elev[1])
        tcs.extend(elev[2]); tris.extend(elev[3])
    
    # Rudder surfaces (small on V-tail)
    for side in [1, -1]:
        y_base = side * 35
        z_base = FUSELAGE_HEIGHT * (0.2 if side > 0 else 0.2)
        rud = make_box_faces(-218, y_base, z_base, 5, 8, 15)
        verts.extend(rud[0]); norms.extend(rud[1])
        tcs.extend(rud[2]); tris.extend(rud[3])
    
    return verts, norms, tcs, tris


def make_reaper_cockpit():
    """FLIR/EO sensor ball under the nose - the Reaper's 'eye'."""
    # Main sensor ball
    ball_v, ball_n, ball_t, ball_tr = make_sphere_faces(
        NOSE_X - 15, 0, -FUSELAGE_HEIGHT + 5, 14, slices=12, stacks=8)
    
    # Mounting pylon (connecting ball to fuselage underside)
    pylon_v, pylon_n, pylon_t, pylon_tr = make_cylinder_along_x(
        NOSE_X - 25, NOSE_X - 5, 0, -FUSELAGE_HEIGHT + 5, 5, segs=8, caps=True)
    
    # Sensor windows (small dark recesses)
    win_v, win_n, win_t, win_tr = [], [], [], []
    for angle in [0, math.pi/2, math.pi, 3*math.pi/2]:
        wx = NOSE_X - 15 + 12 * math.cos(angle) * 0.3
        wy = 14 * 0.8 * math.sin(angle)
        wz = -FUSELAGE_HEIGHT + 5 + 14 * 0.8 * math.cos(angle) * 0.7
        window = make_sphere_faces(wx, wy, wz, 3, slices=6, stacks=4)
        win_v.extend(window[0]); win_n.extend(window[1])
        win_t.extend(window[2]); win_tr.extend(window[3])
    
    v, n, t, tr = merge_geometry(
        (ball_v, ball_n, ball_t, ball_tr),
        (pylon_v, pylon_n, pylon_t, pylon_tr),
        (win_v, win_n, win_t, win_tr),
    )
    return v, n, t, tr


def make_reaper_gear():
    """Tricycle landing gear: nose gear + two main gear."""
    verts, norms, tcs, tris = [], [], [], []
    
    # Nose gear (forward, centreline)
    nose_strut = make_cylinder_along_x(
        140, 140, 0, 0, 3, segs=6, caps=True)
    # Offset: vertical strut going down
    nose_vert = make_box_faces(140, 0, -FUSELAGE_HEIGHT - 25, 3, 4, 25)
    # Nose wheel
    nose_wheel = make_cylinder_along_x(
        137, 143, 0, -FUSELAGE_HEIGHT - 50, 6, segs=8, caps=True)
    # Wheel rotated to be along X axis - use a disc pair instead
    nose_wheel2_v, nose_wheel2_n, nose_wheel2_t, nose_wheel2_tr = [], [], [], []
    # Two discs for wheel
    for x_off in [137, 143]:
        disc = make_disc(x_off, 0, -FUSELAGE_HEIGHT - 50, 8, segs=12, normal=(1 if x_off == 143 else -1, 0, 0))
        # Fix: rotate the disc to be in YZ plane
        # Actually make_disc creates in XY plane at cz. Need to remap.
        pass
    
    # Let me use a simpler approach - just make the gear struts and wheels as boxes+cylinders
    gear_parts = []
    
    # Nose gear
    gear_parts.append(make_box_faces(140, 0, -FUSELAGE_HEIGHT - 18, 4, 5, 18))  # strut
    gear_parts.append(make_box_faces(140, 0, -FUSELAGE_HEIGHT - 38, 5, 7, 3))   # wheel
    
    # Main gear left
    gear_parts.append(make_box_faces(-30, 60, -FUSELAGE_HEIGHT - 18, 4, 5, 18))   # strut
    gear_parts.append(make_box_faces(-30, 60, -FUSELAGE_HEIGHT - 38, 5, 7, 3))    # wheel
    
    # Main gear right
    gear_parts.append(make_box_faces(-30, -60, -FUSELAGE_HEIGHT - 18, 4, 5, 18))  # strut
    gear_parts.append(make_box_faces(-30, -60, -FUSELAGE_HEIGHT - 38, 5, 7, 3))   # wheel
    
    # Gear doors (small plates)
    gear_parts.append(make_box_faces(140, 0, -FUSELAGE_HEIGHT, 8, 12, 1))     # nose door
    gear_parts.append(make_box_faces(-30, 60, -FUSELAGE_HEIGHT, 8, 12, 1))    # left door
    gear_parts.append(make_box_faces(-30, -60, -FUSELAGE_HEIGHT, 8, 12, 1))   # right door
    
    v, n, t, tr = merge_geometry(*gear_parts)
    return v, n, t, tr


def make_reaper_brk():
    """Speed brake / airbrake panels."""
    # Two panels that extend from the top of the fuselage
    # MQ-9 doesn't have prominent airbrakes but we model split panels on the aft body
    verts, norms, tcs, tris = [], [], [], []
    
    # Top brake panel (pops up from fuselage top)
    top_panel = make_box_faces(-100, 0, FUSELAGE_HEIGHT + 5, 20, 15, 2)
    # Side brake panels
    left_panel = make_box_faces(-100, FUSELAGE_WIDTH + 3, 0, 20, 2, 12)
    right_panel = make_box_faces(-100, -FUSELAGE_WIDTH - 3, 0, 20, 2, 12)
    
    v, n, t, tr = merge_geometry(
        (top_panel[0], top_panel[1], top_panel[2], top_panel[3]),
        (left_panel[0], left_panel[1], left_panel[2], left_panel[3]),
        (right_panel[0], right_panel[1], right_panel[2], right_panel[3]),
    )
    return v, n, t, tr


def make_reaper_bay():
    """Ventral weapons bay / hardpoint stores.
    MQ-9 carries Hellfires and GBUs on wing hardpoints, plus a centreline bay."""
    verts, norms, tcs, tris = [], [], [], []
    
    # Centreline bay (fuselage underside)
    bay_box = make_box_faces(20, 0, -FUSELAGE_HEIGHT - 8, 40, 15, 5)
    
    # Hellfire-like missile shapes (cylindrical)
    missiles = []
    for my in [-40, -20, 0, 20, 40]:
        # Missile body
        missile = make_cylinder_along_x(
            10, 55, my, -FUSELAGE_HEIGHT - 18, 3, segs=6, caps=True)
        missiles.append(missile)
        # Nose cone
        nose = make_sphere_faces(57, my, -FUSELAGE_HEIGHT - 18, 3, slices=6, stacks=4)
        missiles.append(nose)
    
    # GBU shapes (larger bombs on outer pylons)
    for my in [-160, -240, 160, 240]:
        gbu = make_cylinder_along_x(
            5, 50, my, -FUSELAGE_HEIGHT - 20, 5, segs=6, caps=True)
        missiles.append(gbu)
    
    all_missile_parts = [(bay_box[0], bay_box[1], bay_box[2], bay_box[3])]
    for m in missiles:
        all_missile_parts.append(m)
    
    v, n, t, tr = merge_geometry(*all_missile_parts)
    return v, n, t, tr


def make_reaper_wing_left():
    """Left wing - very long, thin, with slight dihedral and upturned tips.
    MQ-9 has a wingspan of 66 feet - VERY long wings."""
    # Wing parameters for left side (positive Y)
    root_x = 60         # wing root leading edge
    tip_x = -60         # wing tip leading edge (swept back)
    root_y = FUSELAGE_WIDTH  # start at fuselage edge
    tip_y = WING_SPAN_HALF     # tip Y position
    root_chord = 80
    tip_chord = 25
    root_thick = 4.0
    tip_thick = 1.5
    dihedral = 3.0 * math.pi / 180  # slight dihedral
    
    v, n, t, tr = make_airfoil_wing(
        root_x, tip_x, root_y, tip_y,
        root_chord, tip_chord,
        root_thick, tip_thick,
        segs_span=16, segs_chord=10,
        dihedral_angle=dihedral)
    
    # Wing tip fence / upturned tip (winglet)
    # Small vertical surface at the tip
    winglet = make_box_faces(tip_x - 5, tip_y + 2, 4, 10, 3, 8)
    
    v2, n2, t2, tr2 = merge_geometry(
        (v, n, t, tr),
        (winglet[0], winglet[1], winglet[2], winglet[3]),
    )
    return v2, n2, t2, tr2


def make_reaper_wing_right():
    """Right wing - mirror of left."""
    root_x = 60
    tip_x = -60
    root_y = -FUSELAGE_WIDTH
    tip_y = -WING_SPAN_HALF
    root_chord = 80
    tip_chord = 25
    root_thick = 4.0
    tip_thick = 1.5
    dihedral = 3.0 * math.pi / 180
    
    v, n, t, tr = make_airfoil_wing(
        root_x, tip_x, root_y, tip_y,
        root_chord, tip_chord,
        root_thick, tip_thick,
        segs_span=16, segs_chord=10,
        dihedral_angle=dihedral)
    
    # Winglet (mirror)
    winglet = make_box_faces(tip_x - 5, tip_y - 2, 4, 10, 3, 8)
    
    v2, n2, t2, tr2 = merge_geometry(
        (v, n, t, tr),
        (winglet[0], winglet[1], winglet[2], winglet[3]),
    )
    return v2, n2, t2, tr2


def make_reaper_special():
    """External pod: comm relay, fuel tank, or extra sensor pod.
    Modelled as a streamlined pod on the centreline."""
    # Main pod body - streamlined cylinder
    pod_len = 60
    pod_r = 10
    
    # Pod via loft (streamlined)
    profiles = [
        (0, 2, 2),
        (5, 6, 6),
        (10, pod_r, pod_r),
        (30, pod_r, pod_r),
        (50, pod_r, pod_r),
        (55, 6, 6),
        (60, 2, 2),
    ]
    
    v, n, t, tr = loft_shape(profiles, segs=12)
    
    # Pylon connecting pod to fuselage
    pylon = make_box_faces(30, 0, 10, 30, 5, 10)
    
    v2, n2, t2, tr2 = merge_geometry(
        (v, n, t, tr),
        (pylon[0], pylon[1], pylon[2], pylon[3]),
    )
    return v2, n2, t2, tr2


def make_reaper_prop():
    """4-blade pusher propeller at the rear.
    Modelled facing forward so it spins about the X axis.
    Hub at origin, blades extend in YZ plane."""
    verts, norms, tcs, tris = [], [], [], []
    
    # Hub cylinder (along X)
    hub_r = 6
    hub_len = 8
    hub_v, hub_n, hub_t, hub_tr = [], [], [], []
    segs = 10
    
    # Hub surface along X
    for i in range(segs+1):
        a = 2*math.pi*i/segs
        ny = math.cos(a); nz = math.sin(a)
        hub_v.append((-hub_len/2, hub_r*ny, hub_r*nz))
        hub_n.append((0, ny, nz))
        hub_t.append((0, i/segs))
        hub_v.append((hub_len/2, hub_r*ny, hub_r*nz))
        hub_n.append((0, ny, nz))
        hub_t.append((1, i/segs))
    
    for i in range(segs):
        a = i*2; b = i*2+1; c = (i+1)*2 if i+1 < segs else 0
        d = c+1 if i+1 < segs else 1
        # Handle wrap
        i2 = (i+1) % segs
        a0 = i*2; a1 = i*2+1; b0 = i2*2; b1 = i2*2+1
        hub_tr.append((a0, b0, a1))
        hub_tr.append((a1, b0, b1))
    
    # Hub end caps
    for x_pos, x_norm in [(-hub_len/2, -1), (hub_len/2, 1)]:
        cap_start = len(hub_v)
        hub_v.append((x_pos, 0, 0)); hub_n.append((x_norm,0,0)); hub_t.append((0.5,0.5))
        for i in range(segs):
            a = 2*math.pi*i/segs
            hub_v.append((x_pos, hub_r*math.cos(a), hub_r*math.sin(a)))
            hub_n.append((x_norm,0,0))
            hub_t.append((0.5+0.5*math.cos(a), 0.5+0.5*math.sin(a)))
        for i in range(segs):
            if x_norm > 0:
                hub_tr.append((cap_start, cap_start+1+i, cap_start+1+(i+1)%segs))
            else:
                hub_tr.append((cap_start, cap_start+1+(i+1)%segs, cap_start+1+i))
    
    # 4 Blades
    blade_v, blade_n, blade_t, blade_tr = [], [], [], []
    n_blades = 4
    blade_len = 40
    blade_chord = 12
    blade_thickness = 1.2
    
    for b in range(n_blades):
        angle = 2*math.pi*b/n_blades
        base_idx = len(blade_v)
        
        # Blade: flat tapered shape
        # 5 span-wise stations
        for bi in range(6):
            r = hub_r + blade_len * bi / 5
            twist = 20 * math.pi / 180 * (1 - bi/5)
            
            # Chord tapers toward tip
            chord = blade_chord * (1 - 0.4 * bi / 5)
            
            # Leading and trailing edge
            x_lead = chord/2 * math.cos(twist)
            x_trail = -chord/2 * math.cos(twist)
            z_off = chord/2 * math.sin(twist)
            
            # Upper surface point (leading)
            blade_v.append((x_lead, r*math.cos(angle), r*math.sin(angle) + z_off + blade_thickness))
            blade_n.append((0, math.cos(angle), math.sin(angle)))
            blade_t.append((bi/5, 0.25))
            
            # Upper surface point (trailing)
            blade_v.append((x_trail, r*math.cos(angle), r*math.sin(angle) - z_off + blade_thickness))
            blade_n.append((0, math.cos(angle), math.sin(angle)))
            blade_t.append((bi/5, 0.75))
            
            # Lower surface point (leading)
            blade_v.append((x_lead, r*math.cos(angle), r*math.sin(angle) + z_off - blade_thickness))
            blade_n.append((0, math.cos(angle), math.sin(angle)))
            blade_t.append((bi/5, 0.25))
            
            # Lower surface point (trailing)
            blade_v.append((x_trail, r*math.cos(angle), r*math.sin(angle) - z_off - blade_thickness))
            blade_n.append((0, math.cos(angle), math.sin(angle)))
            blade_t.append((bi/5, 0.75))
        
        # Triangulate blade
        stride = 4  # 4 verts per span station
        for bi in range(5):
            # Upper surface
            ul = base_idx + bi*stride     # upper leading
            ut = base_idx + bi*stride + 1 # upper trailing
            rl = base_idx + (bi+1)*stride
            rt = base_idx + (bi+1)*stride + 1
            
            blade_tr.append((ul, rl, ut))
            blade_tr.append((ut, rl, rt))
            
            # Lower surface
            ll = base_idx + bi*stride + 2
            lt = base_idx + bi*stride + 3
            bl_r = base_idx + (bi+1)*stride + 2
            bt_r = base_idx + (bi+1)*stride + 3
            
            blade_tr.append((ll, lt, bl_r))
            blade_tr.append((lt, bt_r, bl_r))
    
    v, n, t, tr = merge_geometry(
        (hub_v, hub_n, hub_t, hub_tr),
        (blade_v, blade_n, blade_t, blade_tr),
    )
    return v, n, t, tr


# ── TGA texture generators ──────────────────────────────────────────────────

def make_tga(width, height, pixels):
    """Create uncompressed TGA (type 2) from pixel list [(R,G,B), ...].
    TGA format: row 0 = bottom row."""
    header = struct.pack('<BBBHHBHHHHBB',
        0, 0, 2,
        0, 0, 0,
        0, 0,
        width, height,
        24,
        0)
    data = b''
    for r, g, b in pixels:
        data += struct.pack('<BBB', b, g, r)  # TGA is BGR
    return header + data


def make_reaper_texture():
    """Light grey/white UAV body texture with subtle panel lines."""
    w, h = 256, 256
    pixels = []
    base_r, base_g, base_b = 195, 198, 202  # light grey
    
    for y in range(h):
        for x in range(w):
            r, g, b = base_r, base_g, base_b
            
            # Panel lines (horizontal)
            if y % 32 < 2:
                r -= 15; g -= 15; b -= 15
            
            # Panel lines (vertical)
            if x % 48 < 2:
                r -= 12; g -= 12; b -= 12
            
            # Access hatches (small rectangles)
            if 60 <= x <= 90 and 100 <= y <= 115:
                r -= 8; g -= 8; b -= 8
                if x == 60 or x == 90 or y == 100 or y == 115:
                    r -= 15; g -= 15; b -= 15
            
            if 140 <= x <= 175 and 60 <= y <= 80:
                r -= 8; g -= 8; b -= 8
                if x == 140 or x == 175 or y == 60 or y == 80:
                    r -= 15; g -= 15; b -= 15
            
            # Engine exhaust area (darker, upper region)
            if y >= 200 and x >= 100 and x <= 180:
                r -= 20; g -= 18; b -= 15
            
            # Subtle noise/weathering
            noise = ((x * 17 + y * 31 + x*y*7) % 11) - 5
            r += noise; g += noise; b += noise
            
            # Serial number area (light stripe)
            if 50 <= y <= 58:
                r += 5; g += 5; b += 5
            
            r = max(0, min(255, r))
            g = max(0, min(255, g))
            b = max(0, min(255, b))
            pixels.append((r, g, b))
    
    return make_tga(w, h, pixels)


def make_reaper_ctrl_texture():
    """Control surface texture - slightly darker grey."""
    w, h = 256, 256
    pixels = []
    base_r, base_g, base_b = 185, 188, 192
    
    for y in range(h):
        for x in range(w):
            r, g, b = base_r, base_g, base_b
            
            # Hinge lines
            if y < 8 or y > 248:
                r -= 15; g -= 15; b -= 15
            
            # Rib lines
            if x % 32 < 2:
                r -= 10; g -= 10; b -= 10
            
            # Gap between surfaces
            if 126 <= y <= 130:
                r -= 20; g -= 20; b -= 20
            
            noise = ((x * 13 + y * 29) % 9) - 4
            r += noise; g += noise; b += noise
            
            r = max(0, min(255, r))
            g = max(0, min(255, g))
            b = max(0, min(255, b))
            pixels.append((r, g, b))
    
    return make_tga(w, h, pixels)


def make_reaper_cockpit_texture():
    """Black sensor dome / FLIR ball texture."""
    w, h = 256, 256
    pixels = []
    
    for y in range(h):
        for x in range(w):
            r, g, b = 15, 15, 18  # very dark / black
            
            # Sensor lens (dark glass circle)
            cx, cy = 128, 128
            dist = math.sqrt((x-cx)**2 + (y-cy)**2)
            
            if dist < 40:
                # Inner lens
                r, g, b = 8, 8, 12
                if dist < 20:
                    # Glass reflection highlight
                    r, g, b = 25, 28, 35
            elif dist < 60:
                # Housing ring
                r, g, b = 30, 30, 35
                if 50 < dist < 55:
                    # Groove
                    r -= 10; g -= 10; b -= 10
            
            # Sensor apertures
            for ax, ay in [(100, 100), (156, 100), (128, 80), (128, 148)]:
                adist = math.sqrt((x-ax)**2 + (y-ay)**2)
                if adist < 12:
                    r, g, b = 5, 5, 8
            
            noise = ((x * 7 + y * 13) % 5) - 2
            r += noise; g += noise; b += noise
            
            r = max(0, min(255, r))
            g = max(0, min(255, g))
            b = max(0, min(255, b))
            pixels.append((r, g, b))
    
    return make_tga(w, h, pixels)


def make_reaper_gear_texture():
    """Dark steel landing gear texture."""
    w, h = 256, 256
    pixels = []
    base_r, base_g, base_b = 80, 82, 86  # dark steel grey
    
    for y in range(h):
        for x in range(w):
            r, g, b = base_r, base_g, base_b
            
            # Structural lines
            if x % 24 < 2 or y % 24 < 2:
                r -= 8; g -= 8; b -= 8
            
            # Hydraulic lines
            if 80 <= x <= 85 or 170 <= x <= 175:
                r += 10; g += 8; b += 5
            
            # Wheel areas (darker)
            if y > 180:
                r -= 15; g -= 15; b -= 15
                if y > 220:
                    r -= 10; g -= 10; b -= 10  # tire rubber
            
            # Actuator points
            cx, cy = 128, 128
            dist = math.sqrt((x-cx)**2 + (y-cy)**2)
            if dist < 20:
                r += 12; g += 12; b += 15
            
            noise = ((x * 11 + y * 23) % 7) - 3
            r += noise; g += noise; b += noise
            
            r = max(0, min(255, r))
            g = max(0, min(255, g))
            b = max(0, min(255, b))
            pixels.append((r, g, b))
    
    return make_tga(w, h, pixels)


def make_reaper_brk_texture():
    """Airbrake texture - matching grey."""
    w, h = 256, 256
    pixels = []
    base_r, base_g, base_b = 175, 178, 182
    
    for y in range(h):
        for x in range(w):
            r, g, b = base_r, base_g, base_b
            
            # Panel lines
            if x % 24 < 2 or y % 24 < 2:
                r -= 12; g -= 12; b -= 12
            
            # Hinge area
            cx, cy = 128, 128
            dist = math.sqrt((x-cx)**2 + (y-cy)**2)
            if dist < 30:
                r -= 10; g -= 10; b -= 10
            
            noise = ((x * 19 + y * 37) % 9) - 4
            r += noise; g += noise; b += noise
            
            r = max(0, min(255, r))
            g = max(0, min(255, g))
            b = max(0, min(255, b))
            pixels.append((r, g, b))
    
    return make_tga(w, h, pixels)


def make_reaper_bay_texture():
    """Weapons bay / stores texture - dark interior with munition details."""
    w, h = 256, 256
    pixels = []
    base_r, base_g, base_b = 70, 72, 76  # dark bay interior
    
    for y in range(h):
        for x in range(w):
            r, g, b = base_r, base_g, base_b
            
            # Bay interior is darker
            if 20 <= x <= 236 and 20 <= y <= 236:
                r -= 5; g -= 5; b -= 5
            
            # Missile/bomb shapes
            for mx in [64, 128, 192]:
                if abs(x - mx) < 15:
                    r += 15; g += 15; b += 15  # lighter munition body
                    if abs(x - mx) < 5:
                        r -= 10; g -= 10; b -= 10  # dark stripe on munition
            
            # Pylon rails
            if x % 64 < 3:
                r -= 8; g -= 8; b -= 8
            
            # Bay door edges
            if x < 8 or x > 248 or y < 8 or y > 248:
                r += 20; g += 20; b += 20
            
            noise = ((x * 17 + y * 31) % 9) - 4
            r += noise; g += noise; b += noise
            
            r = max(0, min(255, r))
            g = max(0, min(255, g))
            b = max(0, min(255, b))
            pixels.append((r, g, b))
    
    return make_tga(w, h, pixels)


def make_reaper_wl_texture():
    """Left wing texture - light grey with panel lines."""
    w, h = 256, 256
    pixels = []
    base_r, base_g, base_b = 192, 195, 200
    
    for y in range(h):
        for x in range(w):
            r, g, b = base_r, base_g, base_b
            
            # Span-wise panel lines
            if y % 28 < 2:
                r -= 12; g -= 12; b -= 12
            
            # Chord-wise ribs
            if x % 40 < 2:
                r -= 10; g -= 10; b -= 10
            
            # Fuel tank area (centre section)
            if 100 <= x <= 156 and 100 <= y <= 156:
                r -= 5; g -= 5; b -= 5
            
            # Hardpoint marks
            for hy in [64, 128, 192]:
                if abs(y - hy) < 6 and abs(x - 128) < 20:
                    r -= 15; g -= 15; b -= 15
            
            # Navigation light (red for port/left)
            if x > 230 and y < 20:
                r = 220; g = 20; b = 20
            
            noise = ((x * 13 + y * 29 + x*y*3) % 11) - 5
            r += noise; g += noise; b += noise
            
            r = max(0, min(255, r))
            g = max(0, min(255, g))
            b = max(0, min(255, b))
            pixels.append((r, g, b))
    
    return make_tga(w, h, pixels)


def make_reaper_wr_texture():
    """Right wing texture - same as left but green nav light for starboard."""
    w, h = 256, 256
    pixels = []
    base_r, base_g, base_b = 192, 195, 200
    
    for y in range(h):
        for x in range(w):
            r, g, b = base_r, base_g, base_b
            
            # Span-wise panel lines
            if y % 28 < 2:
                r -= 12; g -= 12; b -= 12
            
            # Chord-wise ribs
            if x % 40 < 2:
                r -= 10; g -= 10; b -= 10
            
            # Fuel tank area
            if 100 <= x <= 156 and 100 <= y <= 156:
                r -= 5; g -= 5; b -= 5
            
            # Hardpoint marks
            for hy in [64, 128, 192]:
                if abs(y - hy) < 6 and abs(x - 128) < 20:
                    r -= 15; g -= 15; b -= 15
            
            # Navigation light (green for starboard/right)
            if x > 230 and y < 20:
                r = 20; g = 220; b = 20
            
            noise = ((x * 13 + y * 29 + x*y*3) % 11) - 5
            r += noise; g += noise; b += noise
            
            r = max(0, min(255, r))
            g = max(0, min(255, g))
            b = max(0, min(255, b))
            pixels.append((r, g, b))
    
    return make_tga(w, h, pixels)


def make_reaper_spc_texture():
    """Special payload pod texture - grey with antenna markings."""
    w, h = 256, 256
    pixels = []
    base_r, base_g, base_b = 180, 183, 188
    
    for y in range(h):
        for x in range(w):
            r, g, b = base_r, base_g, base_b
            
            # Longitudinal panel lines
            if x % 32 < 2:
                r -= 12; g -= 12; b -= 12
            
            # Circumferential lines
            if y % 28 < 2:
                r -= 10; g -= 10; b -= 10
            
            # Antenna windows
            cx, cy = 128, 80
            dist = math.sqrt((x-cx)**2 + (y-cy)**2)
            if dist < 25:
                r -= 20; g -= 20; b -= 25  # dark window
                if dist < 10:
                    r += 15; g += 15; b += 20  # sensor lens
            
            # Warning stripes (yellow/black at rear)
            if y > 220:
                stripe = (x // 16) % 2
                if stripe == 0:
                    r, g, b = 200, 180, 0
                else:
                    r, g, b = 30, 30, 30
            
            noise = ((x * 17 + y * 31) % 9) - 4
            r += noise; g += noise; b += noise
            
            r = max(0, min(255, r))
            g = max(0, min(255, g))
            b = max(0, min(255, b))
            pixels.append((r, g, b))
    
    return make_tga(w, h, pixels)


def make_reaper_prop_texture():
    """Propeller texture - dark metal with blade pattern."""
    w, h = 256, 256
    pixels = []
    base_r, base_g, base_b = 55, 58, 62  # dark metal
    
    for y in range(h):
        for x in range(w):
            r, g, b = base_r, base_g, base_b
            
            # Hub circle
            cx, cy = 128, 128
            dist = math.sqrt((x-cx)**2 + (y-cy)**2)
            
            # Blade pattern (4 blades)
            angle = math.atan2(y-cy, x-cx)
            blade = abs(math.sin(angle * 2))  # 4 blades -> 2 peaks per revolution
            
            if dist < 25:  # hub
                r -= 5; g -= 5; b -= 5
                if dist < 12:
                    r += 8; g += 8; b += 8  # spinner highlight
            elif dist < 110 and blade > 0.6:  # blades
                r += 10; g += 10; b += 8
            
            # Blade edges
            if 25 < dist < 110 and abs(blade - 0.6) < 0.08:
                r -= 10; g -= 10; b -= 10
            
            noise = ((x * 17 + y * 31) % 9) - 4
            r += noise; g += noise; b += noise
            
            r = max(0, min(255, r))
            g = max(0, min(255, g))
            b = max(0, min(255, b))
            pixels.append((r, g, b))
    
    return make_tga(w, h, pixels)


# ── Main build functions ────────────────────────────────────────────────────

def build_reaper_body():
    """Build reaper.md3 - main UAV body with all plane_tags."""
    v, n, t, tr = make_reaper_body()
    
    tags = [
        # tag_controls - near wing root for control surfaces
        ('tag_controls', (0, 0, FUSELAGE_HEIGHT), [(1,0,0),(0,1,0),(0,0,1)]),
        # tag_cockpit - under nose for FLIR ball
        ('tag_cockpit', (NOSE_X - 15, 0, -FUSELAGE_HEIGHT), [(1,0,0),(0,1,0),(0,0,1)]),
        # tag_gear - belly centre for landing gear
        ('tag_gear', (30, 0, -FUSELAGE_HEIGHT), [(1,0,0),(0,1,0),(0,0,1)]),
        # tag_breaks - aft body for airbrakes
        ('tag_breaks', (-100, 0, FUSELAGE_HEIGHT), [(1,0,0),(0,1,0),(0,0,1)]),
        # tag_bay - ventral weapons bay
        ('tag_bay', (20, 0, -FUSELAGE_HEIGHT), [(1,0,0),(0,1,0),(0,0,1)]),
        # tag_wingL - left wing root
        ('tag_wingL', (40, FUSELAGE_WIDTH, 0), [(1,0,0),(0,1,0),(0,0,1)]),
        # tag_wingR - right wing root
        ('tag_wingR', (40, -FUSELAGE_WIDTH, 0), [(1,0,0),(0,1,0),(0,0,1)]),
        # tag_special - centreline for pod
        ('tag_special', (-50, 0, -FUSELAGE_HEIGHT), [(1,0,0),(0,1,0),(0,0,1)]),
        # tag_prop1 - at tail for pusher prop
        ('tag_prop1', (-210, 0, FUSELAGE_HEIGHT + 8), [(1,0,0),(0,1,0),(0,0,1)]),
    ]
    
    return build_md3(
        [('reaper_skin', 'models/vehicles/air/reaper/reaper', v, n, t, tr)],
        tags,
        model_name=b'reaper')


def build_reaper_ctrl():
    """Build reaper_ctrl.md3 - control surfaces on tag_controls."""
    v, n, t, tr = make_reaper_ctrl()
    return build_md3(
        [('reaper_ctrl_skin', 'models/vehicles/air/reaper/reaper_ctrl', v, n, t, tr)],
        [],
        model_name=b'reaper_ctrl')


def build_reaper_cockpit():
    """Build reaper_cockpit.md3 - FLIR sensor dome on tag_cockpit."""
    v, n, t, tr = make_reaper_cockpit()
    return build_md3(
        [('reaper_cockpit_skin', 'models/vehicles/air/reaper/reaper_cockpit', v, n, t, tr)],
        [],
        model_name=b'reaper_cockpit')


def build_reaper_gear():
    """Build reaper_gear.md3 - landing gear on tag_gear."""
    v, n, t, tr = make_reaper_gear()
    return build_md3(
        [('reaper_gear_skin', 'models/vehicles/air/reaper/reaper_gear', v, n, t, tr)],
        [],
        model_name=b'reaper_gear')


def build_reaper_brk():
    """Build reaper_brk.md3 - airbrake on tag_breaks."""
    v, n, t, tr = make_reaper_brk()
    return build_md3(
        [('reaper_brk_skin', 'models/vehicles/air/reaper/reaper_brk', v, n, t, tr)],
        [],
        model_name=b'reaper_brk')


def build_reaper_bay():
    """Build reaper_bay.md3 - weapons bay on tag_bay."""
    v, n, t, tr = make_reaper_bay()
    return build_md3(
        [('reaper_bay_skin', 'models/vehicles/air/reaper/reaper_bay', v, n, t, tr)],
        [],
        model_name=b'reaper_bay')


def build_reaper_wl():
    """Build reaper_wl.md3 - left wing on tag_wingL."""
    v, n, t, tr = make_reaper_wing_left()
    return build_md3(
        [('reaper_wl_skin', 'models/vehicles/air/reaper/reaper_wl', v, n, t, tr)],
        [],
        model_name=b'reaper_wl')


def build_reaper_wr():
    """Build reaper_wr.md3 - right wing on tag_wingR."""
    v, n, t, tr = make_reaper_wing_right()
    return build_md3(
        [('reaper_wr_skin', 'models/vehicles/air/reaper/reaper_wr', v, n, t, tr)],
        [],
        model_name=b'reaper_wr')


def build_reaper_spc():
    """Build reaper_spc.md3 - special payload on tag_special."""
    v, n, t, tr = make_reaper_special()
    return build_md3(
        [('reaper_spc_skin', 'models/vehicles/air/reaper/reaper_spc', v, n, t, tr)],
        [],
        model_name=b'reaper_spc')


def build_reaper_prop():
    """Build reaper_prop.md3 - pusher propeller on tag_prop1."""
    v, n, t, tr = make_reaper_prop()
    return build_md3(
        [('reaper_prop_skin', 'models/vehicles/air/reaper/reaper_prop', v, n, t, tr)],
        [],
        model_name=b'reaper_prop')


# ── Verification ───────────────────────────────────────────────────────────

def verify_md3(filepath):
    """Verify an MD3 file: magic, surface name size, tag names."""
    with open(filepath, 'rb') as f:
        data = f.read()
    
    errors = []
    
    if data[:4] != b'IDP3':
        errors.append(f"Bad magic: {data[:4]}")
    
    if len(data) < MD3_HDR_SIZE:
        errors.append(f"File too small: {len(data)} bytes")
        return errors
    
    hdr = struct.unpack('<4si64sIIIIIIIII', data[:MD3_HDR_SIZE])
    ident, version, name, flags, numFrames, numTags, numSurfaces, numSkins, \
        ofsFrames, ofsTags, ofsSurfaces, ofsEnd = hdr
    
    if version != 15:
        errors.append(f"Bad version: {version}")
    
    # Check tags
    tag_offset = ofsTags
    tag_names_found = []
    for t in range(numTags):
        t_off = tag_offset + t * 112
        if t_off + 112 > len(data):
            errors.append(f"Tag {t} extends past end of file")
            break
        tag_name_raw = data[t_off:t_off+64]
        null_pos = tag_name_raw.find(b'\x00')
        if null_pos < 0:
            errors.append(f"Tag {t} name not null-terminated")
        else:
            tag_name = tag_name_raw[:null_pos].decode('ascii', errors='replace')
            tag_names_found.append(tag_name)
    
    # Check surfaces
    surf_offset = ofsSurfaces
    for s in range(numSurfaces):
        if surf_offset + SURF_HDR_SIZE > len(data):
            errors.append(f"Surface {s} header extends past end at offset {surf_offset}")
            break
        
        surf_hdr = struct.unpack('<4s64sIIIIIIIIII', data[surf_offset:surf_offset+SURF_HDR_SIZE])
        surf_ident = surf_hdr[0]
        surf_name_raw = surf_hdr[1]
        
        if surf_ident != b'IDP3':
            errors.append(f"Surface {s} bad magic: {surf_ident}")
        
        if len(surf_name_raw) != 64:
            errors.append(f"Surface {s} name is {len(surf_name_raw)} bytes, expected 64")
        else:
            null_pos = surf_name_raw.find(b'\x00')
            if null_pos >= 0:
                surf_name = surf_name_raw[:null_pos].decode('ascii', errors='replace')
            else:
                errors.append(f"Surface {s} name not null-terminated")
        
        s_flags, s_numFrames, s_numShaders, s_numVerts, s_numTris, \
            s_ofsTris, s_ofsShaders, s_ofsSt, s_ofsXyzNormals, s_ofsEnd = surf_hdr[2:]
        
        surf_end = surf_offset + s_ofsEnd
        if surf_end > len(data):
            errors.append(f"Surface {s} extends past end ({surf_end} > {len(data)})")
        
        # Check shader name is 64 bytes
        shader_offset = surf_offset + s_ofsShaders
        if shader_offset + 68 <= len(data):
            sh_name_raw = data[shader_offset:shader_offset+64]
            if len(sh_name_raw) != 64:
                errors.append(f"Surface {s} shader name is {len(sh_name_raw)} bytes, expected 64")
        
        surf_offset += s_ofsEnd
    
    return errors, tag_names_found


# ── Main ───────────────────────────────────────────────────────────────────

if __name__ == '__main__':
    print("=" * 60)
    print("MQ-9 REAPER DRONE Builder for MFQ3")
    print("Output: " + OUTPUT_DIR)
    print("=" * 60)
    
    # Build all 10 MD3 files
    builders = [
        ('reaper.md3',       build_reaper_body),
        ('reaper_ctrl.md3',  build_reaper_ctrl),
        ('reaper_cockpit.md3', build_reaper_cockpit),
        ('reaper_gear.md3',  build_reaper_gear),
        ('reaper_brk.md3',   build_reaper_brk),
        ('reaper_bay.md3',   build_reaper_bay),
        ('reaper_wl.md3',    build_reaper_wl),
        ('reaper_wr.md3',    build_reaper_wr),
        ('reaper_spc.md3',   build_reaper_spc),
        ('reaper_prop.md3',  build_reaper_prop),
    ]
    
    # Build all 10 textures
    texture_builders = [
        ('reaper.tga',       make_reaper_texture),
        ('reaper_ctrl.tga',  make_reaper_ctrl_texture),
        ('reaper_cockpit.tga', make_reaper_cockpit_texture),
        ('reaper_gear.tga',  make_reaper_gear_texture),
        ('reaper_brk.tga',   make_reaper_brk_texture),
        ('reaper_bay.tga',   make_reaper_bay_texture),
        ('reaper_wl.tga',    make_reaper_wl_texture),
        ('reaper_wr.tga',    make_reaper_wr_texture),
        ('reaper_spc.tga',   make_reaper_spc_texture),
        ('reaper_prop.tga',  make_reaper_prop_texture),
    ]
    
    print("\n--- Building MD3 models ---")
    for name, builder in builders:
        data = builder()
        path = os.path.join(OUTPUT_DIR, name)
        with open(path, 'wb') as f:
            f.write(data)
        
        # Quick stats
        hdr = struct.unpack('<4si64sIIIIIIIII', data[:MD3_HDR_SIZE])
        numSurfaces = hdr[6]
        surf_off = hdr[10]
        total_tris = 0
        total_verts = 0
        for si in range(numSurfaces):
            sh = struct.unpack('<4s64sIIIIIIIIII', data[surf_off:surf_off+SURF_HDR_SIZE])
            total_tris += sh[6]
            total_verts += sh[5]
            surf_off += sh[11]
        
        print(f"  {name}: {len(data):,} bytes | {total_tris} tris | {total_verts} verts")
        
        errs, tags = verify_md3(path)
        if errs:
            print(f"    ❌ ERRORS: {errs}")
        else:
            tag_info = f" | tags: {tags}" if tags else ""
            print(f"    ✅ Verified OK{tag_info}")
    
    print("\n--- Building TGA textures ---")
    for name, builder in texture_builders:
        tga_data = builder()
        path = os.path.join(OUTPUT_DIR, name)
        with open(path, 'wb') as f:
            f.write(tga_data)
        print(f"  {name}: {len(tga_data):,} bytes")
    
    print("\n--- Final verification pass ---")
    md3_files = [n for n, _ in builders]
    all_ok = True
    
    # Expected tags on the body model
    expected_tags = {'tag_controls', 'tag_cockpit', 'tag_gear', 'tag_breaks',
                     'tag_bay', 'tag_wingL', 'tag_wingR', 'tag_special', 'tag_prop1'}
    
    for name in md3_files:
        path = os.path.join(OUTPUT_DIR, name)
        with open(path, 'rb') as f:
            data = f.read()
        
        # Check IDP3 magic
        if data[:4] != b'IDP3':
            print(f"  ❌ {name}: Bad magic {data[:4]}")
            all_ok = False
            continue
        
        # Check first surface name is 64 bytes
        hdr = struct.unpack('<4si64sIIIIIIIII', data[:MD3_HDR_SIZE])
        surf_off = hdr[10]
        if surf_off + SURF_HDR_SIZE <= len(data):
            try:
                sh = struct.unpack('<4s64sIIIIIIIIII', data[surf_off:surf_off+SURF_HDR_SIZE])
                surf_name_raw = sh[1]
                null_pos = surf_name_raw.find(b'\x00')
                surf_name = surf_name_raw[:null_pos].decode('ascii') if null_pos >= 0 else "<bad>"
                print(f"  ✅ {name}: surface name '{surf_name}' ({len(surf_name_raw)} bytes) - CORRECT (64 bytes, not 32!)")
            except struct.error as e:
                print(f"  ❌ {name}: struct error unpacking surface: {e}")
                all_ok = False
        
        # Full verify
        errs, tags_found = verify_md3(path)
        if errs:
            print(f"    ❌ ERRORS: {errs}")
            all_ok = False
        
        # Check body model has all expected tags
        if name == 'reaper.md3':
            tags_set = set(tags_found)
            missing = expected_tags - tags_set
            extra = tags_set - expected_tags
            if missing:
                print(f"    ❌ Missing tags: {missing}")
                all_ok = False
            if extra:
                print(f"    ⚠️  Extra tags: {extra}")
            if not missing:
                print(f"    ✅ All 9 plane_tags present on body model")
    
    if all_ok:
        print("\n🎉 All files verified successfully! Surface names are 64 bytes (MAX_QPATH).")
        print("   All plane_tags confirmed: tag_controls, tag_cockpit, tag_gear, tag_breaks,")
        print("   tag_bay, tag_wingL, tag_wingR, tag_special, tag_prop1")
    else:
        print("\n⚠️  Some files had verification errors!")
    
    print("\n" + "=" * 60)
    print("Build complete.")
    print("=" * 60)