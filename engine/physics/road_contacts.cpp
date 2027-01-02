// After the car has moved by the whole step, the contacts are taken one after the other, the earliest first: back to
// the moment of the touch, impulse, and on for the rest of the step.
#include "physics/road_contacts.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstdio>
#include <vector>

#include "physics/body_touch.h"
#include "physics/contact_world.h"
#include "physics/hull_gap.h"
#include "physics/prop_body.h"
#include "physics/rigid_body.h"
#include "physics/track_collision.h"
#include "physics/vehicle.h"

namespace nfsu {
namespace {

constexpr int kContactsPerStep = 20;    // 0x700e5c
constexpr int kContactsPerPolygon = 2;  // 0x700e60
constexpr int kTimeHalvings = 8;        // 0x46ae60
constexpr float kInside = 0.0001f;      // 0x6b71e4: not further apart than this counts as overlapping
constexpr float kTouching = 0.005f;     // 0x6b71e8
constexpr int kPushes = 20;             // 0x46b260
constexpr float kFirstPush = 0.005f, kPushGrowth = 0.01f, kLastGrowth = 0.1f;
constexpr float kMaxLift = 0.15f;                               // 0x6b724c, upwards and downwards
constexpr rigid::ContactMaterial kRoadMaterial{0.1f, 0.6f};     // 0x466900, 0x46a910: 0x7000d4
constexpr rigid::ContactMaterial kCeilingMaterial{0.1f, 0.3f};  // 0x46a910: 0x6cc7b4, flag 8

struct NearPolygon {
    uint32_t index = 0;
    const CollisionPolygon* polygon = nullptr;
    PolygonSide side = PolygonSide::Unknown;
    int contacts = 0;
    bool wall = false;
};

Vec3 turned(const BodyPose& pose, Vec3 p) {
    return pose.axis[0] * p.x + pose.axis[1] * p.y + pose.axis[2] * p.z;
}

float height_over(const CollisionPolygon& polygon, Vec3 p) {
    return dot(polygon.normal, p) - polygon.plane_d;
}

// The closest points come out relative to the centre of mass.
HullGap gap_to(const ConvexHull& hull, const BodyPose& pose, const CollisionPolygon& polygon) {
    std::vector<Vec3> body, face;
    body.reserve(hull.points.size());
    for (const Vec3& p : hull.points) body.push_back(turned(pose, p));
    for (int k = 0; k < polygon.vertex_count; ++k) face.push_back(polygon.v[k] - pose.position);
    return hull_gap(body, face);
}

// Cheap: a hull that does not reach through the plane of the polygon cannot touch it.
bool cuts_plane(const ConvexHull& hull, const BodyPose& pose, const CollisionPolygon& polygon) {
    const float centre = height_over(polygon, pose.position);
    if (std::fabs(centre) > hull.radius + kInside) return false;
    float lowest = 1e9f, highest = -1e9f;
    for (const Vec3& p : hull.points) {
        const float height = centre + dot(polygon.normal, turned(pose, p));
        lowest = std::min(lowest, height);
        highest = std::max(highest, height);
    }
    return lowest <= kInside && highest >= -kInside;
}

// 0x46b070: the side where the middle of the hull was at the start of the path (0x468ec0).
PolygonSide side_of(const ConvexHull& hull, const BodyPose& start, const CollisionPolygon& polygon) {
    Vec3 lo = hull.points[0], hi = hull.points[0];
    for (const Vec3& p : hull.points) {
        lo = {std::min(lo.x, p.x), std::min(lo.y, p.y), std::min(lo.z, p.z)};
        hi = {std::max(hi.x, p.x), std::max(hi.y, p.y), std::max(hi.z, p.z)};
    }
    const Vec3 middle = start.position + turned(start, (lo + hi) * 0.5f);
    return height_over(polygon, middle) < 0 ? PolygonSide::Back : PolygonSide::Front;
}

// 0x46b260: along the normal in growing steps until the two are apart.
Vec3 way_out(const ConvexHull& hull, const BodyPose& pose, const CollisionPolygon& polygon, Vec3 normal) {
    float way = 0, growth = kFirstPush;
    Vec3 push;
    BodyPose moved = pose;
    for (int i = 0; i < kPushes && gap_to(hull, moved, polygon).distance <= kInside; ++i) {
        way += growth;
        if (growth < kLastGrowth) growth += kPushGrowth;
        push = normal * way;
        push.z = std::clamp(push.z, -kMaxLift, kMaxLift);
        moved.position = pose.position + push;
    }
    return push;
}

bool wall_near(const CollisionPolygon& p, Vec3 centre, float reach) {
    Vec3 lo = p.v[0], hi = p.v[0];
    for (int k = 0; k < p.vertex_count; ++k) {
        lo = {std::min(lo.x, p.v[k].x), std::min(lo.y, p.v[k].y), std::min(lo.z, p.v[k].z)};
        hi = {std::max(hi.x, p.v[k].x), std::max(hi.y, p.v[k].y), std::max(hi.z, p.v[k].z)};
    }
    // The slab reaches one metre behind the face.
    const Vec3 back = p.normal * 1.0f;
    lo = {std::min(lo.x, lo.x - back.x), std::min(lo.y, lo.y - back.y), std::min(lo.z, lo.z - back.z)};
    hi = {std::max(hi.x, hi.x - back.x), std::max(hi.y, hi.y - back.y), std::max(hi.z, hi.z - back.z)};
    const Vec3 d{std::max(std::max(lo.x - centre.x, centre.x - hi.x), 0.0f),
                 std::max(std::max(lo.y - centre.y, centre.y - hi.y), 0.0f),
                 std::max(std::max(lo.z - centre.z, centre.z - hi.z), 0.0f)};
    return dot(d, d) <= reach * reach;
}

std::vector<NearPolygon> near_polygons(const TrackCollision& collision, Vec3 centre, float reach,
                                       const std::vector<HeldSide>& held, bool ground) {
    std::vector<uint32_t> found;
    collision.data().collect(centre.x - reach, centre.y - reach, centre.x + reach, centre.y + reach, found);
    std::vector<NearPolygon> out;
    for (const uint32_t i : found) {
        const CollisionPolygon& p = collision.data().polygons()[i];
        const bool wall = (polygon_kind_of(p) & polygon_kind::Wall) != 0;
        if (wall) {
            if (!wall_near(p, centre, reach)) continue;
            out.push_back({i, &p, PolygonSide::Unknown, 0, true});
            continue;
        }
        if (!ground || std::fabs(height_over(p, centre)) > reach) continue;
        const auto known = std::find_if(held.begin(), held.end(), [i](const HeldSide& h) { return h.polygon == i; });
        out.push_back({i, &p, known == held.end() ? PolygonSide::Unknown : known->side, 0, false});
    }
    return out;
}

// Distance between the car hull and the 1 m slab of a wall polygon, relative to the centre of mass.
float wall_gap(const ConvexHull& hull, const BodyPose& pose, const CollisionPolygon& polygon) {
    std::vector<Vec3> body, slab;
    body.reserve(hull.points.size());
    slab.reserve(size_t(2 * polygon.vertex_count));
    for (const Vec3& p : hull.points) body.push_back(turned(pose, p));
    for (int k = 0; k < polygon.vertex_count; ++k) {
        slab.push_back(polygon.v[k] - pose.position);
        slab.push_back(polygon.v[k] - polygon.normal * 1.0f - pose.position);
    }
    return hull_gap(body, slab).distance;
}

// The push out of a wall slab and the contact point, both from the pose the hull is tested at.
bool wall_push(const ConvexHull& hull, const BodyPose& pose, const CollisionPolygon& polygon, Vec3& normal,
               Vec3& push, Vec3& point_world) {
    std::array<Vec3, 4> local{};
    for (int i = 0; i < polygon.vertex_count; ++i) {
        const Vec3 d = polygon.v[i] - pose.position;
        local[static_cast<size_t>(i)] = {dot(d, pose.axis[0]), dot(d, pose.axis[1]), dot(d, pose.axis[2])};
    }
    const Vec3 n_local{dot(polygon.normal, pose.axis[0]), dot(polygon.normal, pose.axis[1]),
                       dot(polygon.normal, pose.axis[2])};
    const ConvexHull slab = ConvexHull::slab(local.data(), polygon.vertex_count, n_local, 1.0f);
    HullPush out;
    const Vec3 up_local{dot(Vec3{0, 0, 1}, pose.axis[0]), dot(Vec3{0, 0, 1}, pose.axis[1]),
                        dot(Vec3{0, 0, 1}, pose.axis[2])};
    if (!hull_overlap(hull, slab, up_local, out)) return false;
    const Vec3 dir_world = turned(pose, out.dir);
    Vec3 flat{dir_world.x, dir_world.y, 0};
    const float len = rigid::length(flat);
    if (len < 0.1f || out.depth <= 0) return false;
    flat = flat * (1.0f / len);

    float least = 1e9f;
    for (const Vec3& p : hull.points) least = std::min(least, dot(p, out.dir));
    Vec3 point;
    int found = 0;
    for (const Vec3& p : hull.points)
        if (dot(p, out.dir) < least + 0.02f) point = point + p, ++found;
    point = point * (1.0f / static_cast<float>(found));
    const Vec3 n = n_local;
    if (!slab.contains(point - n * dot(point - local[0], n), 0.05f)) {
        const std::vector<Vec3> inside = clip_to_hull({local.begin(), local.begin() + polygon.vertex_count}, hull);
        if (!inside.empty()) {
            point = {};
            for (const Vec3& p : inside) point = point + p;
            point = point * (1.0f / static_cast<float>(inside.size()));
        }
    }
    normal = flat;
    push = flat * out.depth;
    point_world = pose.position + turned(pose, point);
    return true;
}

std::optional<RoadTouch> find_wall_touch(const ConvexHull& hull, const BodyPath& path,
                                         const CollisionPolygon& polygon) {
    if (dot(polygon.normal, path.end.position - polygon.v[0]) <= 0) return {};
    if (wall_gap(hull, path.end, polygon) > kInside) return {};
    RoadTouch touch;
    float inside = 0, apart = path.duration;
    BodyPose pose = path.end;
    for (int i = 0; i < kTimeHalvings; ++i) {
        touch.back = (apart - inside) * 0.5f + inside;
        pose = path.before_end(touch.back);
        const float distance = wall_gap(hull, pose, polygon);
        if (distance > kInside && distance <= kTouching) break;
        (distance <= kInside ? inside : apart) = touch.back;
    }
    BodyPose contact = wall_gap(hull, pose, polygon) <= kInside ? pose : path.before_end(inside);
    if (!wall_push(hull, contact, polygon, touch.normal, touch.push, touch.point)) return {};
    touch.upright = std::fabs(polygon.normal.z) < rigid::kWallNormalZ;
    return touch;
}

}  // namespace

BodyPose BodyPath::before_end(float back) const {
    const float share = duration > 0 ? (duration - back) / duration : 1.0f;
    const auto between = [share](Vec3 from, Vec3 to) { return (to - from) * share + from; };
    BodyPose pose{between(start.position, end.position), {}, between(start.velocity, end.velocity)};
    for (int k = 0; k < 3; ++k) pose.axis[k] = between(start.axis[k], end.axis[k]);
    return pose;
}

std::optional<RoadTouch> find_road_touch(const ConvexHull& hull, const BodyPath& path, const CollisionPolygon& polygon,
                                         PolygonSide& side) {
    if (!cuts_plane(hull, path.end, polygon) || gap_to(hull, path.end, polygon).distance > kInside) return {};
    RoadTouch touch;
    float inside = 0, apart = path.duration;
    BodyPose pose;
    for (int i = 0; i < kTimeHalvings; ++i) {
        touch.back = (apart - inside) * 0.5f + inside;
        pose = path.before_end(touch.back);
        const float distance = gap_to(hull, pose, polygon).distance;
        if (distance > kInside && distance <= kTouching) break;
        (distance <= kInside ? inside : apart) = touch.back;
    }
    if (side == PolygonSide::Unknown) side = side_of(hull, path.start, polygon);
    touch.normal = polygon.normal * (side == PolygonSide::Back ? -1.0f : 1.0f);
    touch.push = way_out(hull, pose, polygon, touch.normal);
    pose.position = pose.position + touch.push;
    const HullGap gap = gap_to(hull, pose, polygon);
    touch.point = pose.position + (gap.on_a + gap.on_b) * 0.5f;  // 0x46b8c0
    return touch;
}

BodyPose Vehicle::pose() const {
    return {body_.pos, {body_.axis[0], body_.axis[1], body_.axis[2]}, body_.vel};
}

// 0x46b5e0. The spin is not taken back with the rest. The parts follow before and after the impulse (0x46b744,
// 0x46b75a): the second time the wheels stand still, so the springs do not take the jump for a movement.
void Vehicle::take_road_contact(BodyPath& path, const RoadTouch& touch, uint32_t polygon,
                                rigid::ContactMaterial material) {
    const BodyPose at = path.before_end(touch.back);
    body_.pos = at.position + touch.push;
    for (int k = 0; k < 3; ++k) body_.axis[k] = at.axis[k];
    rigid::make_square(body_.axis);
    body_.momentum = at.velocity * body_.mass;
    refit_parts();
    note_contact();

    const Vec3 r = touch.point - body_.pos, closing = body_.vel + cross(body_.omega, r);
    const float approach = dot(closing, touch.normal);
    if (approach < 0) {
        const rigid::ContactMass mass{collision_term(r, touch.normal), collision_inv_mass()};
        const Vec3 impulse = rigid::contact_impulse(touch.normal, closing, mass, against_fixed(material));
        BodyContact contact;
        contact.point = touch.point;
        contact.velocity = body_.vel;
        contact.sliding = rigid::length(closing - touch.normal * approach);
        contact.road = RoadPolygonHit{polygon, normalize(impulse)};
        Vec3 applied;
        apply_fixed_impulse(r, impulse, &applied);
        contact.impulse = rigid::length(applied);
        road_contacts_.add(contact);
        road_impulse_ = std::max(road_impulse_, contact.impulse);
    }
    refit_parts();
    path.start = pose();
    path.duration = touch.back;
    move(touch.back);
    path.end = pose();
}

void Vehicle::take_wall_contact(BodyPath& path, const RoadTouch& touch, uint32_t polygon) {
    const BodyPose at = path.before_end(touch.back);
    body_.pos = at.position + touch.push;
    for (int k = 0; k < 3; ++k) body_.axis[k] = at.axis[k];
    rigid::make_square(body_.axis);
    body_.momentum = at.velocity * body_.mass;
    refit_parts();
    last_collision_time_ = double(time_);
    note_contact();
    const Vec3 r = touch.point - body_.pos;
    note_end_touch(r);
    const Vec3 closing = body_.vel + cross(body_.omega, r);
    const float approach = dot(closing, touch.normal);
    if (approach < 0) {
        rigid::ContactMaterial material = rigid::kCarMaterial;
        if (touch.upright && std::fabs(dot(normalize(r), body_.axis[0])) < 0.9f)
            material.restitution *= 0.5f;
        const rigid::ContactMass mass{collision_term(r, touch.normal), collision_inv_mass()};
        const Vec3 impulse = rigid::contact_impulse(touch.normal, closing, mass, against_fixed(material));
        Vec3 applied;
        apply_fixed_impulse(r, impulse, &applied);
        const float j = rigid::length(applied);
        BodyContact contact;
        contact.point = body_.pos + r;
        contact.velocity = body_.vel;
        contact.impulse = j;
        contact.sliding = rigid::length(closing - touch.normal * approach);
        contacts_.add(contact);
        if (touch.upright) wall_hit_.add(polygon + 1, j, ticks());
        wall_impulse_ = std::max(wall_impulse_, j);
        ++wall_contacts_;
    }
    refit_parts();
    path.start = pose();
    path.duration = touch.back;
    move(touch.back);
    path.end = pose();
}

void Vehicle::meet_road(const TrackCollision& collision, ContactWorld* world) {
    road_impulse_ = 0;
    wall_impulse_ = 0;
    wall_contacts_ = 0;
    // Without a car hull the box fallback is not used for the road body, but wall contacts still use it.
    const bool ground = info_.hull != nullptr;
    BodyPath path{step_start_, pose(), step_dt_};
    const float moved = rigid::length(path.end.position - path.start.position);
    std::vector<NearPolygon> near = near_polygons(collision, body_.pos, hull_->radius + moved, held_sides_, ground);
    int taken = 0;
    for (; taken < kContactsPerStep; ++taken) {
        if (world && !world->can_contact()) break;
        NearPolygon* first = nullptr;
        RoadTouch earliest;
        for (NearPolygon& n : near) {
            if (n.contacts >= kContactsPerPolygon) continue;
            const std::optional<RoadTouch> touch = n.wall ? find_wall_touch(*hull_, path, *n.polygon)
                                                           : find_road_touch(*hull_, path, *n.polygon, n.side);
            if (touch && (!first || touch->back > earliest.back)) first = &n, earliest = *touch;
        }
        if (!first) break;
        if (world && !world->take_contact()) break;
        ++first->contacts;
        if (first->wall)
            take_wall_contact(path, earliest, first->index);
        else
            take_road_contact(path, earliest, first->index,
                              first->polygon->is_ground() ? kRoadMaterial : kCeilingMaterial);
        if (world) world->mark_vehicle_touch(*this, ContactWorld::polygon_key(first->index), false);
    }
    held_sides_.clear();
    for (const NearPolygon& n : near)
        if (!n.wall && n.side != PolygonSide::Unknown) held_sides_.push_back({n.index, n.side});
    if (taken > 0) refresh_state();
}

namespace {

struct QueueTouch {
    float back = 0;  // s before the end of the current remaining path
    Vec3 n;          // from b to a
    Vec3 point;      // world at the touch
    float depth = 0;
};

Vec3 posed_turn(const BodyPose& p, Vec3 v) {
    return p.axis[0] * v.x + p.axis[1] * v.y + p.axis[2] * v.z;
}

Vec3 posed_local(const BodyPose& p, Vec3 v) {
    return {dot(v, p.axis[0]), dot(v, p.axis[1]), dot(v, p.axis[2])};
}

void posed_points(const ConvexHull& hull, const BodyPose& pose, std::vector<Vec3>& out) {
    out.clear();
    out.reserve(hull.points.size());
    for (const Vec3& p : hull.points) out.push_back(posed_turn(pose, p) + pose.position);
}

float posed_gap(const ConvexHull& ha, const BodyPose& pa, const ConvexHull& hb, const BodyPose& pb,
                std::vector<Vec3>& apts, std::vector<Vec3>& bpts) {
    posed_points(ha, pa, apts);
    posed_points(hb, pb, bpts);
    return hull_gap(apts, bpts).distance;
}

// Earliest touch of two convex bodies along their remaining step paths (0x467700, 0x468fe0).
bool find_queue_touch(const ConvexHull& ha, const BodyPath& pa, const ConvexHull& hb, const BodyPath& pb,
                      bool horizontal, QueueTouch& out) {
    const float dur = std::min(pa.duration, pb.duration);
    if (!(dur > 0)) return false;
    const float moved = rigid::length(pa.end.position - pa.start.position) +
                        rigid::length(pb.end.position - pb.start.position);
    const Vec3 apart_end = pb.end.position - pa.end.position;
    const float reach = ha.radius + hb.radius + moved + 0.05f;
    if (dot(apart_end, apart_end) > reach * reach) return false;

    std::vector<Vec3> apts, bpts;
    if (posed_gap(ha, pa.end, hb, pb.end, apts, bpts) > 0.0001f) return false;
    const bool came_in = posed_gap(ha, pa.before_end(dur), hb, pb.before_end(dur), apts, bpts) > 0.0001f;
    float inside = 0;
    if (came_in) {
        float apart = dur;
        for (int k = 0; k < 8; ++k) {
            const float mid = (apart - inside) * 0.5f + inside;
            if (posed_gap(ha, pa.before_end(mid), hb, pb.before_end(mid), apts, bpts) <= 0.0001f)
                inside = mid;
            else
                apart = mid;
        }
    } else {
        inside = dur;
    }
    out.back = inside;
    const BodyPose ta = pa.before_end(inside), tb = pb.before_end(inside);
    const Vec3 off = tb.position - ta.position;
    Vec3 axes[3];
    for (int k = 0; k < 3; ++k) axes[k] = posed_local(ta, tb.axis[k]);
    const ConvexHull other = hb.placed(axes, posed_local(ta, off));
    HullPush push;
    const Vec3 up_local = horizontal ? posed_local(ta, Vec3{0, 0, 1}) : Vec3{};
    if (hull_overlap(ha, other, up_local, push)) {
        Vec3 n = posed_turn(ta, push.dir);
        if (horizontal) n.z = 0;
        if (rigid::length(n) <= 0.1f) return false;
        out.n = normalize(n);
        out.depth = push.depth;
        out.point = ta.position + posed_turn(ta, contact_point(ha, other, push.dir));
        return true;
    }
    posed_points(ha, ta, apts);
    posed_points(hb, tb, bpts);
    const HullGap gap = hull_gap(apts, bpts);
    Vec3 dir = gap.on_a - gap.on_b;
    if (horizontal) dir.z = 0;
    if (rigid::length(dir) <= 0.1f) return false;
    out.n = normalize(dir);
    out.point = (gap.on_a + gap.on_b) * 0.5f;
    out.depth = 0;
    return true;
}

}  // namespace

void ContactWorld::resolve_contacts(const TrackCollision& collision, const std::vector<Vehicle*>& cars,
                                    const std::vector<PropBody*>& props,
                                    const std::vector<TrainPartPath>& train_parts, float dt, const Train* train,
                                    const ContactCallbacks& callbacks) {
    struct QueueCar {
        Vehicle* v = nullptr;
        BodyPath path;
        std::vector<NearPolygon> near;
        bool touched = false;
        bool ground = true;
    };
    std::vector<QueueCar> queue;
    queue.reserve(cars.size());
    for (Vehicle* v : cars) {
        if (!v) continue;
        QueueCar q;
        q.v = v;
        v->road_impulse_ = 0;
        v->wall_impulse_ = 0;
        v->wall_contacts_ = 0;
        q.path = BodyPath{v->step_start_, v->pose(), std::max(v->step_dt_, 0.0f)};
        q.ground = v->info_.hull != nullptr;
        const float moved = rigid::length(q.path.end.position - q.path.start.position);
        q.near = near_polygons(collision, v->body_.pos, v->hull_->radius + moved, v->held_sides_, q.ground);
        queue.push_back(std::move(q));
    }
    std::vector<PropBody*> props_live;
    for (PropBody* p : props)
        if (p) props_live.push_back(p);

    const size_t nc = queue.size(), np = props_live.size(), nt = train_parts.size();
    std::vector<uint8_t> car_car(nc * nc, 0), car_prop(nc * np, 0), prop_prop(np * np, 0), car_train(nc * nt, 0),
        prop_train(np * nt, 0);
    const auto index_pair = [](size_t n, size_t i, size_t k) { return n ? i * n + k : 0; };

    const auto prop_path = [&](const PropBody& p) {
        BodyPath path;
        if (p.state_ == PropState::Loose && p.last_step_ > 0) {
            path.start.position = p.start_.position;
            for (int k = 0; k < 3; ++k) path.start.axis[k] = p.start_.axis[k];
            path.start.velocity = p.start_.velocity;
            path.end.position = p.position_;
            for (int k = 0; k < 3; ++k) path.end.axis[k] = p.axis_[k];
            path.end.velocity = p.velocity_;
            path.duration = p.last_step_;
        } else {
            BodyPose pose;
            pose.position = p.position_;
            for (int k = 0; k < 3; ++k) pose.axis[k] = p.axis_[k];
            pose.velocity = p.velocity_;
            path.start = path.end = pose;
            path.duration = p.state_ == PropState::Loose ? 0.0f : dt;
        }
        return path;
    };
    const auto put_prop = [](PropBody& p, const BodyPose& pose) {
        p.position_ = pose.position;
        for (int k = 0; k < 3; ++k) p.axis_[k] = pose.axis[k];
        p.momentum_ = pose.velocity * p.mass_;
    };
    const auto put_car = [](Vehicle& v, const BodyPose& pose) {
        v.body_.pos = pose.position;
        for (int k = 0; k < 3; ++k) v.body_.axis[k] = pose.axis[k];
        rigid::make_square(v.body_.axis);
        v.body_.momentum = pose.velocity * v.body_.mass;
        v.refit_parts();
    };

    for (int step = 0; step < kContactsPerStep && can_contact(); ++step) {
        enum class Kind { None, Track, PropGround, Car, CarProp, PropProp, CarTrain, PropTrain };
        Kind kind = Kind::None;
        size_t ca = 0, cb = 0, cn = 0, pi = 0, pj = 0, ti = 0;
        float best = -1.0f;
        RoadTouch touch;
        PropBody::GroundTouch prop_touch;
        size_t prop_ground_index = 0;
        QueueTouch extra_touch;
        // Track polygons against every car.
        for (size_t i = 0; i < nc; ++i) {
            QueueCar& q = queue[i];
            for (size_t k = 0; k < q.near.size(); ++k) {
                NearPolygon& n = q.near[k];
                if (n.contacts >= kContactsPerPolygon) continue;
                const std::optional<RoadTouch> hit = n.wall ? find_wall_touch(*q.v->hull_, q.path, *n.polygon)
                                                             : find_road_touch(*q.v->hull_, q.path, *n.polygon, n.side);
                if (hit && hit->back > best) {
                    kind = Kind::Track;
                    ca = i;
                    cn = k;
                    best = hit->back;
                    touch = *hit;
                }
            }
        }
        // Track polygons against every loose prop.
        for (size_t i = 0; i < np; ++i) {
            PropBody& p = *props_live[i];
            if (p.state_ != PropState::Loose || p.still_ || p.lost_) continue;
            for (size_t k = 0; k < p.near_.size(); ++k) {
                PropGround& g = p.near_[k];
                if (g.contacts >= 2 || !p.overlaps(g)) continue;
                const PropBody::GroundTouch t = p.touch_of(g);
                if (t.back > best) {
                    kind = Kind::PropGround;
                    pi = i;
                    prop_ground_index = k;
                    best = t.back;
                    prop_touch = t;
                }
            }
        }
        // Car against car.
        for (size_t i = 0; i < nc; ++i) {
            for (size_t k = i + 1; k < nc; ++k) {
                if (car_car[index_pair(nc, i, k)] >= 2) continue;
                Vehicle& a = *queue[i].v, &b = *queue[k].v;
                if (!a.body_active_ && !b.body_active_) continue;
                float back = 0;
                if (Vehicle::car_touch_time(a, queue[i].path, b, queue[k].path, back) && back > best) {
                    kind = Kind::Car;
                    ca = i;
                    cb = k;
                    best = back;
                }
            }
        }
        // Car against prop.
        for (size_t i = 0; i < nc; ++i) {
            for (size_t k = 0; k < np; ++k) {
                if (car_prop[index_pair(np, i, k)] >= 2) continue;
                PropBody& p = *props_live[k];
                if (p.lost_) continue;
                const BodyPath pp = prop_path(p);
                QueueTouch t;
                if (find_queue_touch(*queue[i].v->hull_, queue[i].path, p.hull(), pp, false, t) && t.back > best) {
                    kind = Kind::CarProp;
                    ca = i;
                    pj = k;
                    best = t.back;
                    extra_touch = t;
                }
            }
        }
        // Prop against prop.
        for (size_t i = 0; i < np; ++i) {
            for (size_t k = i + 1; k < np; ++k) {
                if (prop_prop[index_pair(np, i, k)] >= 2) continue;
                PropBody& a = *props_live[i], &b = *props_live[k];
                if (a.lost_ || b.lost_) continue;
                if (a.state_ != PropState::Loose && b.state_ != PropState::Loose) continue;
                const BodyPath pa = prop_path(a), pb = prop_path(b);
                QueueTouch t;
                if (find_queue_touch(a.hull(), pa, b.hull(), pb, false, t) && t.back > best) {
                    kind = Kind::PropProp;
                    pi = i;
                    pj = k;
                    best = t.back;
                    extra_touch = t;
                }
            }
        }
        // Car against train parts.
        for (size_t i = 0; i < nc; ++i) {
            for (size_t k = 0; k < nt; ++k) {
                if (car_train[index_pair(nt, i, k)] >= 2) continue;
                if (!train_parts[k].hull) continue;
                QueueTouch t;
                if (find_queue_touch(*queue[i].v->hull_, queue[i].path, *train_parts[k].hull, train_parts[k].path,
                                     true, t) &&
                    t.back > best) {
                    kind = Kind::CarTrain;
                    ca = i;
                    ti = k;
                    best = t.back;
                    extra_touch = t;
                }
            }
        }
        // Prop against train parts.
        for (size_t i = 0; i < np; ++i) {
            PropBody& p = *props_live[i];
            if (p.lost_) continue;
            for (size_t k = 0; k < nt; ++k) {
                if (prop_train[index_pair(nt, i, k)] >= 2) continue;
                if (!train_parts[k].hull) continue;
                const BodyPath pp = prop_path(p);
                QueueTouch t;
                if (find_queue_touch(p.hull(), pp, *train_parts[k].hull, train_parts[k].path, false, t) &&
                    t.back > best) {
                    kind = Kind::PropTrain;
                    pi = i;
                    ti = k;
                    best = t.back;
                    extra_touch = t;
                }
            }
        }
        if (kind == Kind::None) break;
        if (!take_contact()) break;
        if (kind == Kind::Track) {
            QueueCar& q = queue[ca];
            NearPolygon& n = q.near[cn];
            ++n.contacts;
            if (n.wall)
                q.v->take_wall_contact(q.path, touch, n.index);
            else
                q.v->take_road_contact(q.path, touch, n.index,
                                       n.polygon->is_ground() ? kRoadMaterial : kCeilingMaterial);
            mark_vehicle_touch(*q.v, polygon_key(n.index), false);
            q.touched = true;
        } else if (kind == Kind::PropGround) {
            PropBody& p = *props_live[pi];
            PropGround& g = p.near_[prop_ground_index];
            ++g.contacts;
            p.take_contact(g, prop_touch);
            mark_touch(prop_key(p), polygon_key(g.polygon));
        } else if (kind == Kind::Car) {
            QueueCar& qa = queue[ca];
            QueueCar& qb = queue[cb];
            ++car_car[index_pair(nc, ca, cb)];
            float j = 0;
            if (Vehicle::collide_paths(*qa.v, qa.path, *qb.v, qb.path, &j)) {
                const bool crash = qa.v->crash_partner_ == qb.v || qb.v->crash_partner_ == qa.v;
                mark_touch(vehicle_key(*qa.v), vehicle_key(*qb.v), crash);
                qa.touched = qb.touched = true;
                if (callbacks.car_hit) callbacks.car_hit(*qa.v, *qb.v, j);
            } else {
                if (qa.v->crash_partner_ == qb.v) qa.v->crash_partner_ = nullptr;
                if (qb.v->crash_partner_ == qa.v) qb.v->crash_partner_ = nullptr;
            }
        } else if (kind == Kind::CarProp) {
            ++car_prop[index_pair(np, ca, pj)];
            QueueCar& qc = queue[ca];
            PropBody& p = *props_live[pj];
            const BodyPath pp = prop_path(p);
            const BodyPose ca_pose = qc.path.before_end(extra_touch.back);
            const BodyPose p_pose = pp.before_end(extra_touch.back);
            const float car_speed = rigid::length(ca_pose.velocity);
            const bool was_standing = p.state_ == PropState::Standing;
            const bool was_loose = p.state_ == PropState::Loose;
            put_car(*qc.v, ca_pose);
            put_prop(p, p_pose);
            BodyTouch bt;
            bt.n = extra_touch.n;
            bt.r_a = extra_touch.point - qc.v->body_.pos;
            bt.r_b = extra_touch.point - p.position_;
            bt.depth = extra_touch.depth;
            PropContact pc;
            qc.v->resolve_prop_touch(p, bt, 0.0f, &pc);
            qc.path.start = qc.v->pose();
            qc.path.duration = extra_touch.back;
            if (extra_touch.back > 0) qc.v->move(extra_touch.back);
            qc.path.end = qc.v->pose();
            qc.v->refresh_state();
            if (p.state_ == PropState::Loose) {
                if (!was_loose) p.find_ground(extra_touch.back, collision);
                if (extra_touch.back > 0) {
                    p.advance(extra_touch.back);
                } else {
                    p.start_ = {p.position_, {p.axis_[0], p.axis_[1], p.axis_[2]}, p.velocity_};
                    p.last_step_ = 0;
                }
            }
            mark_touch(vehicle_key(*qc.v), prop_key(p));
            qc.touched = true;
            if (callbacks.car_prop_hit) callbacks.car_prop_hit(*qc.v, p, pc, was_standing, car_speed);
        } else if (kind == Kind::PropProp) {
            ++prop_prop[index_pair(np, pi, pj)];
            PropBody& a = *props_live[pi], &b = *props_live[pj];
            const BodyPath pa = prop_path(a), pb = prop_path(b);
            const BodyPose ta = pa.before_end(extra_touch.back), tb = pb.before_end(extra_touch.back);
            const bool a_loose = a.state_ == PropState::Loose;
            const bool b_loose = b.state_ == PropState::Loose;
            PropBody& mover = a_loose ? a : b;
            PropBody& other = a_loose ? b : a;
            put_prop(a, ta);
            put_prop(b, tb);
            BodyTouch bt;
            bt.n = a_loose ? extra_touch.n : extra_touch.n * -1.0f;
            bt.r_a = extra_touch.point - mover.position_;
            bt.r_b = extra_touch.point - other.position_;
            bt.depth = extra_touch.depth;
            mover.resolve_touch(other, bt, 0.0f);
            if (!a_loose && a.state_ == PropState::Loose) a.find_ground(extra_touch.back, collision);
            if (!b_loose && b.state_ == PropState::Loose) b.find_ground(extra_touch.back, collision);
            if (mover.state_ == PropState::Loose) {
                if (extra_touch.back > 0) {
                    mover.advance(extra_touch.back);
                } else {
                    mover.start_ = {mover.position_, {mover.axis_[0], mover.axis_[1], mover.axis_[2]}, mover.velocity_};
                    mover.last_step_ = 0;
                }
            }
            if (other.state_ == PropState::Loose) {
                if (extra_touch.back > 0) {
                    other.advance(extra_touch.back);
                } else {
                    other.start_ = {other.position_, {other.axis_[0], other.axis_[1], other.axis_[2]}, other.velocity_};
                    other.last_step_ = 0;
                }
            }
            mark_touch(prop_key(a), prop_key(b));
            if (callbacks.prop_hit) callbacks.prop_hit(a, b);
        } else if (kind == Kind::CarTrain) {
            ++car_train[index_pair(nt, ca, ti)];
            QueueCar& qc = queue[ca];
            Vehicle& car = *qc.v;
            const BodyPose car_pose = qc.path.before_end(extra_touch.back);
            const BodyPose train_pose = train_parts[ti].path.before_end(extra_touch.back);
            put_car(car, car_pose);
            Vehicle::FixedBody body;
            body.train = true;
            body.velocity = train_pose.velocity;
            const Vec3 r = extra_touch.point - car.body_.pos;
            const float j = car.resolve_contact(extra_touch.n, extra_touch.depth, &r, body);
            qc.path.start = car.pose();
            qc.path.duration = extra_touch.back;
            if (extra_touch.back > 0) car.move(extra_touch.back);
            qc.path.end = car.pose();
            car.refresh_state();
            if (train) mark_touch(vehicle_key(car), train_key(*train, uint32_t(ti)), false);
            qc.touched = true;
            if (j > 0 && callbacks.train_hit) callbacks.train_hit(car, j);
        } else if (kind == Kind::PropTrain) {
            ++prop_train[index_pair(nt, pi, ti)];
            PropBody& p = *props_live[pi];
            const BodyPath pp = prop_path(p);
            const BodyPose p_pose = pp.before_end(extra_touch.back);
            const BodyPose train_pose = train_parts[ti].path.before_end(extra_touch.back);
            const bool was_loose = p.state_ == PropState::Loose;
            put_prop(p, p_pose);
            const Vec3 r = extra_touch.point - p.position_;
            const Vec3 v = p.velocity_at(r) - train_pose.velocity;
            const Vec3 n = extra_touch.n;
            if (dot(v, n) < 0) {
                const rigid::ContactMaterial material{
                    std::max(p.material().restitution, rigid::kCarMaterial.restitution),
                    std::max(p.material().friction, rigid::kCarMaterial.friction)};
                const rigid::ContactMass mass{p.impulse_term(r, n), p.inv_mass()};
                if (p.fixed()) {
                    const float j = rigid::normal_impulse(n, v, mass, material);
                    const float share = p.hold_or_release(r, n * j);
                    if (!p.fixed()) p.apply_impulse(r, rigid::contact_impulse(n, v, mass, material) * share);
                } else {
                    p.apply_impulse(r, rigid::contact_impulse(n, v, mass, material));
                }
            }
            if (p.state_ == PropState::Loose) {
                if (!was_loose) p.find_ground(extra_touch.back, collision);
                if (extra_touch.back > 0) {
                    p.advance(extra_touch.back);
                } else {
                    p.start_ = {p.position_, {p.axis_[0], p.axis_[1], p.axis_[2]}, p.velocity_};
                    p.last_step_ = 0;
                }
            }
            if (train) mark_touch(prop_key(p), train_key(*train, uint32_t(ti)), false);
        }
    }
    for (QueueCar& q : queue) {
        q.v->held_sides_.clear();
        for (const NearPolygon& n : q.near)
            if (!n.wall && n.side != PolygonSide::Unknown) q.v->held_sides_.push_back({n.index, n.side});
        if (q.touched) q.v->refresh_state();
    }
}

}  // namespace nfsu
