// Contact resolution against Speed.exe 1.4: reference vectors produced by running Contact::ResolveImpulse
// (0x46bae0) from the reconstructed ELF in Unicorn with a 24-bit x87 control word.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "assets/chunk.h"
#include "check.h"
#include "core/file.h"
#include "fpu24.h"
#include "physics/car_info.h"
#include "physics/convex_hull.h"
#include "physics/ground.h"
#include "physics/vehicle.h"

using namespace nfsu;
using nfsu::test::check;

namespace {

struct PoseInput {
    std::array<float, 3> forward;
    std::array<float, 3> left;
    std::array<float, 3> position;
    std::array<float, 3> velocity;
    std::array<float, 3> omega;
};

Vec3 to_vec(const std::array<float, 3>& a) { return {a[0], a[1], a[2]}; }

const CarInfo& golf(const std::string& game_dir) {
    static const std::vector<CarInfo> loaded =
        load_car_infos(ChunkFile::load(path_join(game_dir, "Global/GLOBALB.BUN")));
    return find_car_info(loaded, "GOLF");
}

CarInfo info_for(const CarInfo& base, float mass, const std::array<float, 9>& inertia) {
    CarInfo info = base;
    info.mass = mass;
    info.dimensions = {4.0f, 2.0f, 1.0f};
    info.cg_offset = {};
    info.ground_yaw_inertia = 1.0f;
    info.inertia_matrix.fill(0.0f);
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) info.inertia_matrix[static_cast<size_t>(r * 4 + c)] = inertia[size_t(r * 3 + c)];
    info.inertia_matrix[15] = 1.0f;
    info.hull = std::make_shared<ConvexHull>(ConvexHull::box({-2, -1, -0.5f}, {2, 1, 0.5f}));
    return info;
}

Vehicle make_vehicle(const std::string& game_dir, const FlatGround& ground, float mass,
                     const std::array<float, 9>& inertia, const PoseInput& in) {
    Vehicle v(info_for(golf(game_dir), mass, inertia), ground);
    const Vec3 f = to_vec(in.forward), l = to_vec(in.left), u = cross(f, l);
    const Vec3 om = to_vec(in.omega);
    const std::array<float, 3> local = {dot(om, f), dot(om, l), dot(om, u)};
    std::array<float, 3> li{};
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) li[size_t(r)] += inertia[size_t(r * 3 + c)] * local[size_t(c)];
    const Vec3 spin = f * li[0] + l * li[1] + u * li[2];
    VehicleMotion m = v.motion();
    m.position = to_vec(in.position);
    m.forward = f;
    m.left = l;
    m.velocity = to_vec(in.velocity);
    m.spin = spin;
    m.wheel_speed = {0, 0, 0, 0};
    m.rpm = 1000;
    m.gear = 0;
    m.nitrous = false;
    v.set_motion(m);
    return v;
}

bool close_to(float got, float want, float tol = 5e-4f) {
    return std::fabs(got - want) <= tol * std::max(1.0f, std::fabs(want));
}

void check_vec(const char* name, Vec3 got, const std::array<float, 3>& want) {
    const bool ok = close_to(got.x, want[0]) && close_to(got.y, want[1]) && close_to(got.z, want[2]);
    char buf[192];
    std::snprintf(buf, sizeof(buf), "%s: %.6f %.6f %.6f wanted %.6f %.6f %.6f", name, got.x, got.y, got.z, want[0],
                  want[1], want[2]);
    check(ok, buf);
}

}  // namespace

NFSU_TEST_DATA(contact_original_wall_high_speed) {
    const Fpu24 fpu;
    const FlatGround ground;
    // Contact::ResolveImpulse against a wall polygon at high speed: the 30 m/s brake adds to the impulse before
    // Collision::AddContactImpulse (0x465830), and the arm is shortened. Values from the ELF oracle.
    const std::array<float, 9> inertia = {1.363441936f, 0.265231471f, 0.424475032f,
                                          0.265231471f, 1.296347441f, -0.383295783f,
                                          0.424475032f, -0.383295783f, 1.286653311f};
    const PoseInput pose = {{-0.718668981f, -0.683820924f, -0.126110430f},
                            {0.648842109f, -0.594263364f, -0.475242013f},
                            {1.274332224f, 4.477089425f, 1.154205897f},
                            {-18.935164230f, -32.017042498f, -7.644155238f},
                            {-0.766072704f, 1.264505436f, -1.277094480f}};
    Vehicle v = make_vehicle(game_dir, ground, 1.350515700f, inertia, pose);
    const Vec3 point = {2.703097541f, 3.116837466f, 1.899449124f};
    const Vec3 normal = {-0.796582369f, 0.604530007f, 0.0f};
    const Vec3 arm = point - to_vec(pose.position);
    const float j = v.resolve_contact(normal, 0.0f, &arm, Vehicle::upright_wall());
    check(close_to(j, 6.61093616f), "wall impulse " + std::to_string(j));
    check_vec("wall velocity", v.velocity(), {-21.4126339f, -29.4428902f, -7.56922817f});
    check_vec("wall omega", v.angular_velocity(), {-1.06902289f, 1.15904748f, -1.32571375f});
}

NFSU_TEST_DATA(contact_original_wall_glancing) {
    const Fpu24 fpu;
    const FlatGround ground;
    // A glancing car-wall hit below the brake speed: Contact_IsSideSwipeCandidate (0x46c620) halves restitution
    // because the arm is not straight ahead, then friction acts along the wall. Values from the ELF oracle.
    const std::array<float, 9> inertia = {1.805765732f, 0.361770533f, 0.193049165f,
                                          0.361770533f, 1.051712250f, 0.906150716f,
                                          0.193049165f, 0.906150716f, 2.457532481f};
    const PoseInput pose = {{-0.374865488f, 0.606820846f, 0.700888241f},
                            {0.280578665f, -0.646301897f, 0.709626290f},
                            {-0.226115026f, 1.270043504f, 0.525356154f},
                            {-12.902525839f, -3.767304319f, 8.878073225f},
                            {0.060688038f, 0.783885582f, 0.818783158f}};
    Vehicle v = make_vehicle(game_dir, ground, 2.110143691f, inertia, pose);
    const Vec3 point = {0.956840218f, 0.256486437f, 0.249734636f};
    const Vec3 normal = {0.944398572f, -0.328802884f, 0.0f};
    const Vec3 arm = point - to_vec(pose.position);
    const float j = v.resolve_contact(normal, 0.0f, &arm, Vehicle::upright_wall());
    check(close_to(j, 18.0238476f), "glancing impulse " + std::to_string(j));
    check_vec("glancing velocity", v.velocity(), {-4.6551857f, -4.96109676f, 7.00352955f});
    check_vec("glancing omega", v.angular_velocity(), {-0.0432529151f, -1.37428772f, 3.68007398f});
}

NFSU_TEST_DATA(contact_original_car_pair) {
    const Fpu24 fpu;
    const FlatGround ground;
    // Contact::ResolveImpulse between two moving cars with rotated non-diagonal inertia. Values from the ELF oracle.
    const std::array<float, 9> inertia_a = {1.186941399f, -0.298307714f, 0.225416187f,
                                            -0.298307714f, 1.966489645f, -0.657890417f,
                                            0.225416187f, -0.657890417f, 1.674454099f};
    const std::array<float, 9> inertia_b = {2.569432366f, -0.436886256f, 0.257201837f,
                                            -0.436886256f, 2.009021332f, 0.253501154f,
                                            0.257201837f, 0.253501154f, 2.374337674f};
    const PoseInput pose_a = {{0.826356688f, -0.049577737f, 0.560960491f},
                              {0.526605229f, 0.421007338f, -0.738538932f},
                              {0.0f, 0.0f, 0.0f},
                              {5.394426331f, 14.721812286f, 0.231812104f},
                              {0.965007425f, 0.685645901f, -1.743874247f}};
    const PoseInput pose_b = {{0.572399104f, -0.608173842f, -0.549985312f},
                              {-0.132673454f, 0.593203534f, -0.794044912f},
                              {1.905764761f, 0.672323933f, -0.439999299f},
                              {5.065931635f, -7.958952063f, 0.072429838f},
                              {-0.456534965f, -0.596358045f, 0.340296430f}};
    Vehicle a = make_vehicle(game_dir, ground, 1.204539866f, inertia_a, pose_a);
    Vehicle b = make_vehicle(game_dir, ground, 2.271396303f, inertia_b, pose_b);
    float j = 0;
    const bool hit = Vehicle::collide(a, b, &j);
    check(hit && close_to(j, 9.95779228f), "car pair impulse " + std::to_string(j));
    check_vec("car A velocity", a.velocity(), {4.57435513f, 9.40364838f, 0.361827791f});
    check_vec("car A omega", a.angular_velocity(), {1.33226693f, 0.869545937f, -3.30837941f});
    check_vec("car B velocity", b.velocity(), {5.73386097f, -3.62743044f, -0.0334649496f});
    check_vec("car B omega", b.angular_velocity(), {-1.92569566f, -0.457622796f, 0.257083505f});
}
