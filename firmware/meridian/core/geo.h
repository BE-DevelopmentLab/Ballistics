// Target location and steering for saved targets (like a rangefinder's "laser locate" and "steer back").
//
// locate(): where a laser shot landed, from the shooter's GPS position, the line-of-sight range, the incline and
//           the true bearing at the moment of the shot.
// aim():    bearing, incline and range from one point to another (the reverse).
// steer():  how far to turn and tilt the rifle from where it points now to bring a saved target back into the scope.
//
// Treats the laser as a straight line from the shooter (GPS position -> earth-centred coordinates -> back), so it is
// exact on the WGS84 ellipsoid and includes the earth's curvature. Refraction bends the beam by about 0.001 degree per
// km, which is ignored. The real error comes from the sensors: 1 degree of compass error is 14 m sideways at 800 m,
// and GPS is good to about 3 m.
#pragma once

#include <cmath>

namespace geo {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;
constexpr double kA = 6378137.0;              // WGS84 semi-major axis, m
constexpr double kE2 = 6.69437999014e-3;      // WGS84 first eccentricity squared
constexpr double kOnDeg = 1.0;                // within this many degrees on both axes = "ON" (about the compass accuracy)

struct Point { double lat_deg = 0, lon_deg = 0, alt_m = 0; };

inline double wrap360(double d) { d = std::fmod(d, 360.0); return d < 0 ? d + 360.0 : d; }
inline double wrap180(double d) { d = wrap360(d); return d > 180.0 ? d - 360.0 : d; }

struct Ecef { double x, y, z; };

inline Ecef to_ecef(const Point& p) {
    const double la = p.lat_deg * kDeg, lo = p.lon_deg * kDeg, s = std::sin(la), c = std::cos(la);
    const double N = kA / std::sqrt(1.0 - kE2 * s * s);
    return {(N + p.alt_m) * c * std::cos(lo), (N + p.alt_m) * c * std::sin(lo), (N * (1.0 - kE2) + p.alt_m) * s};
}

inline Point from_ecef(const Ecef& e) {
    const double p = std::hypot(e.x, e.y);
    double lat = std::atan2(e.z, p * (1.0 - kE2)), N = kA, alt = 0;
    for (int i = 0; i < 5; ++i) {                     // converges to well under a millimetre in 3 rounds
        const double s = std::sin(lat);
        N = kA / std::sqrt(1.0 - kE2 * s * s);
        alt = p / std::cos(lat) - N;
        lat = std::atan2(e.z, p * (1.0 - kE2 * N / (N + alt)));
    }
    return Point{lat / kDeg, std::atan2(e.y, e.x) / kDeg, alt};
}

// Where the laser hit: the end of a straight line of the given slant range, leaving `from` at incline_deg (+ up)
// and bearing_deg (from true north). Exact on the WGS84 ellipsoid, earth curvature included.
inline Point locate(const Point& from, double range_m, double incline_deg, double bearing_deg) {
    const double la = from.lat_deg * kDeg, lo = from.lon_deg * kDeg;
    const double h = range_m * std::cos(incline_deg * kDeg);
    const double e = h * std::sin(bearing_deg * kDeg), n = h * std::cos(bearing_deg * kDeg), u = range_m * std::sin(incline_deg * kDeg);
    const double sla = std::sin(la), cla = std::cos(la), slo = std::sin(lo), clo = std::cos(lo);
    const Ecef o = to_ecef(from);
    return from_ecef(Ecef{o.x - slo * e - sla * clo * n + cla * clo * u,
                          o.y + clo * e - sla * slo * n + cla * slo * u,
                          o.z + cla * n + sla * u});
}

struct Aim { double bearing_deg = 0, incline_deg = 0, range_m = 0, horizontal_m = 0; };

// Bearing (true), incline and straight-line range from `from` to `to`.
inline Aim aim(const Point& from, const Point& to) {
    const Ecef a = to_ecef(from), b = to_ecef(to);
    const double dx = b.x - a.x, dy = b.y - a.y, dz = b.z - a.z;
    const double la = from.lat_deg * kDeg, lo = from.lon_deg * kDeg;
    const double sla = std::sin(la), cla = std::cos(la), slo = std::sin(lo), clo = std::cos(lo);
    const double e = -slo * dx + clo * dy;
    const double n = -sla * clo * dx - sla * slo * dy + cla * dz;
    const double u = cla * clo * dx + cla * slo * dy + sla * dz;
    Aim r;
    r.horizontal_m = std::hypot(e, n);
    r.bearing_deg = r.horizontal_m > 0 ? wrap360(std::atan2(e, n) / kDeg) : 0;
    r.incline_deg = std::atan2(u, r.horizontal_m) / kDeg;
    r.range_m = std::sqrt(e * e + n * n + u * u);
    return r;
}

// Steering cue from where the rifle points now to a saved target.
struct Steer {
    bool ok = false;                 // false: nothing to steer to (no saved angles)
    bool from_gps = false;           // true: worked out from the GPS positions, so it is right after the shooter moves
    double range_m = 0;              // line-of-sight range to the target from here
    double bearing_deg = 0, incline_deg = 0;   // where the target is from here
    double turn_deg = 0;             // + = turn right
    double tilt_deg = 0;             // + = raise the muzzle
    double moved_m = 0;              // how far the shooter is from where the target was ranged
    bool on = false;                 // within kOnDeg on both axes
};

// shot_from / here: positions, or nullptr when there was / is no GPS fix. Without both positions the cue assumes
// the shooter has not moved and uses the saved bearing and incline directly.
inline Steer steer(const Point* shot_from, double range_m, double incline_deg, double bearing_deg,
                   const Point* here, double now_bearing_deg, double now_pitch_deg) {
    Steer s;
    s.ok = true;
    if (shot_from && here) {
        const Point tgt = locate(*shot_from, range_m, incline_deg, bearing_deg);
        const Aim a = aim(*here, tgt);
        s.from_gps = true;
        s.range_m = a.range_m; s.bearing_deg = a.bearing_deg; s.incline_deg = a.incline_deg;
        s.moved_m = aim(*shot_from, *here).horizontal_m;
    } else {
        s.range_m = range_m; s.bearing_deg = wrap360(bearing_deg); s.incline_deg = incline_deg;
    }
    s.turn_deg = wrap180(s.bearing_deg - now_bearing_deg);
    s.tilt_deg = s.incline_deg - now_pitch_deg;
    s.on = std::fabs(s.turn_deg) <= kOnDeg && std::fabs(s.tilt_deg) <= kOnDeg;
    return s;
}

}  // namespace geo
