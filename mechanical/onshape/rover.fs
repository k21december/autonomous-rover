FeatureScript 3149;
import(path : "onshape/std/common.fs", version : "3149.0");

// Rover chassis features. Every dimension comes from a Part Studio variable (#name) that chassis.py sets
// from params.py, so editing a variable in Onshape regenerates the chassis.
// Frame: X forward, Y left, Z up. Origin: deck centre in plan, Z = 0 on the deck underside.
// Printed parts: Deck, Motor mount xx, Battery bay, Sonar bracket xx, PCB standoff Hn, IMU pad.
// Bodies named "REF ..." are bought parts modelled as envelopes, only for the clearance check.

function V(context is Context, n is string) { return getVariable(context, n); }

function cuboid(context is Context, id is Id, c1 is Vector, c2 is Vector) returns Query
{
    fCuboid(context, id, { "corner1" : c1, "corner2" : c2 });
    return qCreatedBy(id, EntityType.BODY);
}

function cyl(context is Context, id is Id, a is Vector, b is Vector, r) returns Query
{
    fCylinder(context, id, { "bottomCenter" : a, "topCenter" : b, "radius" : r });
    return qCreatedBy(id, EntityType.BODY);
}

function setName(context is Context, q is Query, s is string)
{
    setProperty(context, { "entities" : q, "propertyType" : PropertyType.NAME, "value" : s });
}

function cut(context is Context, id is Id, targets is Query, tools is Query)
{
    opBoolean(context, id, { "tools" : tools, "targets" : targets, "operationType" : BooleanOperationType.SUBTRACTION });
}

function join(context is Context, id is Id, tools is Query)
{
    opBoolean(context, id, { "tools" : tools, "operationType" : BooleanOperationType.UNION });
}

// The deck is the only solid containing this point (names set by an earlier feature are not visible here).
function deckQ(context is Context) returns Query
{
    return qContainsPoint(qBodyType(qEverything(EntityType.BODY), BodyType.SOLID), vector(0 * millimeter, 0 * millimeter, V(context, "deck_t") / 2));
}

// Move bodies built in a local sonar frame (n = +X, t = +Y) to plate origin (ox, oy) rotated by ang about Z.
function place(context is Context, id is Id, q is Query, ox, oy, ang)
{
    const T = transform(vector(ox, oy, 0 * millimeter)) * rotationAround(line(vector(0, 0, 0) * meter, vector(0, 0, 1)), ang);
    opTransform(context, id, { "bodies" : q, "transform" : T });
}

function sonarFrames(context is Context) returns array
{
    const a = V(context, "sr_angle");
    return [["left", V(context, "sr1_x"), V(context, "sr1_y"), a],
            ["front", V(context, "sr0_x"), 0 * millimeter, 0 * degree],
            ["right", V(context, "sr1_x"), -V(context, "sr1_y"), -a]];
}

// [label, sx, sy] for the four corners
const CORNERS = [["FL", 1, 1], ["FR", 1, -1], ["RL", -1, 1], ["RR", -1, -1]];

function shaftZ(context is Context) { return -V(context, "motor_drop") - V(context, "gb_h") / 2; }
function wheelInY(context is Context) { return V(context, "track") / 2 - V(context, "wheel_w") / 2; }
function gbOutY(context is Context) { return wheelInY(context) - V(context, "hub_gap"); }
function gbInY(context is Context) { return gbOutY(context) - V(context, "gb_t"); }

annotation { "Feature Type Name" : "Rover deck" }
export const roverDeck = defineFeature(function(context is Context, id is Id, definition is map)
    precondition {}
    {
        const L = V(context, "deck_l");
        const W = V(context, "deck_w");
        setName(context, cuboid(context, id + "d", vector(-L / 2, -W / 2, 0 * millimeter), vector(L / 2, W / 2, V(context, "deck_t"))), "Deck");
    });

annotation { "Feature Type Name" : "Rover motor mounts" }
export const roverMotorMounts = defineFeature(function(context is Context, id is Id, definition is map)
    precondition {}
    {
        const z0 = shaftZ(context);
        const p2 = V(context, "hole_pitch") / 2;
        const yin = gbInY(context);
        const t = V(context, "mount_t");
        const hx = V(context, "wheelbase") / 2 - V(context, "shaft_holes");
        const w2 = V(context, "mount_w") / 2;
        const zb = z0 - p2 - V(context, "mount_below");
        for (var c in CORNERS)
        {
            const x0 = c[1] * hx;
            const sy = c[2];
            const plate = cuboid(context, id + ("p" ~ c[0]), vector(x0 - w2, sy * (yin - t), zb), vector(x0 + w2, sy * yin, 0 * millimeter));
            const h1 = cyl(context, id + ("a" ~ c[0]), vector(x0, sy * (yin - t - 1 * millimeter), z0 + p2), vector(x0, sy * (yin + 1 * millimeter), z0 + p2), V(context, "motor_hole") / 2);
            const h2 = cyl(context, id + ("b" ~ c[0]), vector(x0, sy * (yin - t - 1 * millimeter), z0 - p2), vector(x0, sy * (yin + 1 * millimeter), z0 - p2), V(context, "motor_hole") / 2);
            cut(context, id + ("c" ~ c[0]), plate, qUnion([h1, h2]));
            setName(context, plate, "Motor mount " ~ c[0]);
        }
    });

annotation { "Feature Type Name" : "Rover battery bay" }
export const roverBatteryBay = defineFeature(function(context is Context, id is Id, definition is map)
    precondition {}
    {
        const bx = V(context, "bat_x");
        const ix = V(context, "bat_l") / 2 + V(context, "bay_gap");
        const iy = V(context, "bat_w") / 2 + V(context, "bay_gap");
        const ox = ix + V(context, "bay_wall");
        const oy = iy + V(context, "bay_wall");
        const h = V(context, "bay_h");
        const outer = cuboid(context, id + "o", vector(bx - ox, -oy, -h), vector(bx + ox, oy, 0 * millimeter));
        const inner = cuboid(context, id + "i", vector(bx - ix, -iy, -h - 1 * millimeter), vector(bx + ix, iy, 1 * millimeter));
        cut(context, id + "c", outer, inner);
        setName(context, outer, "Battery bay");
        // strap slots through the deck, just outside the walls
        const sw = V(context, "strap_w") / 2;
        const y0 = oy + 1 * millimeter;
        const y1 = y0 + V(context, "strap_t");
        var slots = [];
        var k = 0;
        for (var sx in [-1, 1])
            for (var sy in [-1, 1])
            {
                const xc = bx + sx * V(context, "strap_dx");
                slots = append(slots, cuboid(context, id + ("s" ~ k), vector(xc - sw, sy * y0, -1 * millimeter), vector(xc + sw, sy * y1, V(context, "deck_t") + 1 * millimeter)));
                k += 1;
            }
        cut(context, id + "sc", deckQ(context), qUnion(slots));
    });

annotation { "Feature Type Name" : "Rover sonar brackets" }
export const roverSonarBrackets = defineFeature(function(context is Context, id is Id, definition is map)
    precondition {}
    {
        const pt = V(context, "plate_t");
        const pw = V(context, "plate_w") / 2;
        const zc = V(context, "sr_z");
        const pz0 = zc - V(context, "plate_h") / 2;
        const pz1 = zc + V(context, "plate_h") / 2;
        const fw = V(context, "foot_w") / 2;
        const hx = V(context, "sr_hole_x") / 2;
        const hz = V(context, "sr_hole_z") / 2;
        for (var f in sonarFrames(context))
        {
            const n = f[0];
            const plate = cuboid(context, id + ("p" ~ n), vector(-pt, -pw, pz0), vector(0 * millimeter, pw, pz1));
            const foot = cuboid(context, id + ("f" ~ n), vector(-V(context, "foot_d"), -fw, V(context, "deck_t")), vector(0 * millimeter, fw, pz0 + 1 * millimeter));
            join(context, id + ("u" ~ n), qUnion([plate, foot]));
            var holes = [];
            var k = 0;
            for (var s in [[-1, -1], [-1, 1], [1, -1], [1, 1]])
            {
                holes = append(holes, cyl(context, id + ("h" ~ n ~ k), vector(-pt - 1 * millimeter, s[0] * hx, zc + s[1] * hz), vector(1 * millimeter, s[0] * hx, zc + s[1] * hz), V(context, "sr_hole") / 2));
                k += 1;
            }
            cut(context, id + ("c" ~ n), plate, qUnion(holes));
            place(context, id + ("m" ~ n), plate, f[1], f[2], f[3]);
            setName(context, plate, "Sonar bracket " ~ n);
        }
    });

annotation { "Feature Type Name" : "Rover PCB standoffs" }
export const roverPcbStandoffs = defineFeature(function(context is Context, id is Id, definition is map)
    precondition {}
    {
        // pcb_holes = [[ref, x, y], ...] in the KiCad frame (mm, lower-left origin, +y up), from mount_holes.json
        const bw = V(context, "pcb_bw");
        const bh = V(context, "pcb_bh");
        const z0 = V(context, "deck_t");
        const z1 = z0 + V(context, "so_h");
        for (var h in V(context, "pcb_holes"))
        {
            const u = h[1] * millimeter - bw / 2;
            const v = h[2] * millimeter - bh / 2;
            const x = V(context, "pcb_cx") + v;  // KiCad +y -> chassis +X (antenna forward)
            const y = V(context, "pcb_cy") - u;  // KiCad +x -> chassis -Y
            const so = cyl(context, id + ("s" ~ h[0]), vector(x, y, z0), vector(x, y, z1), V(context, "so_d") / 2);
            const bore = cyl(context, id + ("b" ~ h[0]), vector(x, y, z0 + 1 * millimeter), vector(x, y, z1 + 1 * millimeter), V(context, "so_hole") / 2);
            cut(context, id + ("c" ~ h[0]), so, bore);
            setName(context, so, "PCB standoff " ~ h[0]);
        }
    });

annotation { "Feature Type Name" : "Rover IMU pad" }
export const roverImuPad = defineFeature(function(context is Context, id is Id, definition is map)
    precondition {}
    {
        const x = V(context, "imu_x");
        const l = V(context, "imu_l") / 2;
        const w = V(context, "imu_w") / 2;
        const z0 = V(context, "deck_t");
        const z1 = z0 + V(context, "imu_t");
        const pad = cuboid(context, id + "p", vector(x - l, -w, z0), vector(x + l, w, z1));
        var holes = [];
        for (var s in [-1, 1])
        {
            const hx = x + s * V(context, "imu_hole_dx") / 2;
            holes = append(holes, cyl(context, id + ("h" ~ (s + 1)), vector(hx, V(context, "imu_hole_y"), z0 + 0.5 * millimeter), vector(hx, V(context, "imu_hole_y"), z1 + 1 * millimeter), V(context, "imu_hole") / 2));
        }
        cut(context, id + "c", pad, qUnion(holes));
        setName(context, pad, "IMU pad");
    });

annotation { "Feature Type Name" : "Rover wiring slots" }
export const roverWiringSlots = defineFeature(function(context is Context, id is Id, definition is map)
    precondition {}
    {
        const z0 = -1 * millimeter;
        const z1 = V(context, "deck_t") + 1 * millimeter;
        const wl = V(context, "wire_l") / 2;
        const ww = V(context, "wire_w") / 2;
        const ll = V(context, "lead_l") / 2;
        const lw = V(context, "lead_w") / 2;
        const lx = V(context, "lead_x");
        const wy = V(context, "wire_y");
        const tools = qUnion([
            cuboid(context, id + "ml", vector(-wl, wy - ww, z0), vector(wl, wy + ww, z1)),   // left motor leads
            cuboid(context, id + "mr", vector(-wl, -wy - ww, z0), vector(wl, -wy + ww, z1)), // right motor leads
            cuboid(context, id + "bl", vector(lx - ll, -lw, z0), vector(lx + ll, lw, z1))    // battery leads
        ]);
        cut(context, id + "c", deckQ(context), tools);
    });

annotation { "Feature Type Name" : "Rover reference parts" }
export const roverReference = defineFeature(function(context is Context, id is Id, definition is map)
    precondition {}
    {
        const z0 = shaftZ(context);
        const hb = V(context, "wheelbase") / 2;
        const wy = wheelInY(context);
        const yo = gbOutY(context);
        const yi = gbInY(context);
        const ym = (yo + yi) / 2;
        const so = V(context, "shaft_out");
        const gbIn = V(context, "gb_l") - so;   // shaft axis to the gearbox end at the can
        for (var c in CORNERS)
        {
            const sx = c[1];
            const sy = c[2];
            setName(context, cyl(context, id + ("w" ~ c[0]), vector(sx * hb, sy * wy, z0), vector(sx * hb, sy * (wy + V(context, "wheel_w")), z0), V(context, "wheel_d") / 2), "REF wheel " ~ c[0]);
            // gearbox incl. the mounting ear (modelled at full section: conservative), then the can to the terminal end
            const gb = cuboid(context, id + ("g" ~ c[0]), vector(sx * (hb + so + V(context, "ear_l")), sy * yi, z0 - V(context, "gb_h") / 2), vector(sx * (hb - gbIn), sy * yo, z0 + V(context, "gb_h") / 2));
            const can = cuboid(context, id + ("n" ~ c[0]), vector(sx * (hb - gbIn), sy * (ym - V(context, "can_t") / 2), z0 - V(context, "can_h") / 2), vector(sx * (hb - V(context, "motor_len")), sy * (ym + V(context, "can_t") / 2), z0 + V(context, "can_h") / 2));
            join(context, id + ("j" ~ c[0]), qUnion([gb, can]));
            setName(context, gb, "REF motor " ~ c[0]);
        }
        const bx = V(context, "bat_x");
        setName(context, cuboid(context, id + "bat", vector(bx - V(context, "bat_l") / 2, -V(context, "bat_w") / 2, -V(context, "bat_h")), vector(bx + V(context, "bat_l") / 2, V(context, "bat_w") / 2, 0 * millimeter)), "REF battery 2x18650");
        // PCB plus component envelope, antenna overhang applied to the whole front edge (conservative)
        const pz = V(context, "deck_t") + V(context, "so_h");
        const cx = V(context, "pcb_cx");
        const cy = V(context, "pcb_cy");
        setName(context, cuboid(context, id + "pcb", vector(cx - V(context, "pcb_bh") / 2, cy - V(context, "pcb_bw") / 2, pz), vector(cx + V(context, "pcb_bh") / 2 + V(context, "antenna"), cy + V(context, "pcb_bw") / 2, pz + V(context, "pcb_t") + V(context, "pcb_comp_h"))), "REF PCB envelope");
        // HC-SR04 modules: board on spacers in front of each bracket plate, two transducers
        const k0 = V(context, "sr_spacer");
        const k1 = k0 + V(context, "sr_pcb");
        const k2 = k0 + V(context, "sr_depth");
        const zc = V(context, "sr_z");
        for (var f in sonarFrames(context))
        {
            const n = f[0];
            const b = cuboid(context, id + ("sb" ~ n), vector(k0, -V(context, "sr_w") / 2, zc - V(context, "sr_h") / 2), vector(k1, V(context, "sr_w") / 2, zc + V(context, "sr_h") / 2));
            var parts = [b];
            for (var s in [-1, 1])
                parts = append(parts, cyl(context, id + ("st" ~ n ~ (s + 1)), vector(k1, s * V(context, "sr_pitch") / 2, zc), vector(k2, s * V(context, "sr_pitch") / 2, zc), V(context, "sr_td") / 2));
            join(context, id + ("sj" ~ n), qUnion(parts));
            place(context, id + ("sm" ~ n), b, f[1], f[2], f[3]);
            setName(context, b, "REF sonar " ~ n);
        }
    });
