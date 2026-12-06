#include "stonefish_ros/CameraExposureLock.h"
#include <iostream>

struct Camera
{
    bool automatic = true;
    int writes = 0;
    void setAutomaticExposure(bool enabled) { automatic = enabled; ++writes; }
    bool getAutomaticExposure() const { return automatic; }
};
struct OldCamera {};
struct BrokenCamera : Camera { void setAutomaticExposure(bool) { ++writes; } };
#define CHECK(c) do { if(!(c)) { std::cerr << "Failed line " << __LINE__ << "\n"; return 1; } } while(false)

int main()
{
    using sf::CameraExposureLock;
    Camera camera; CameraExposureLock lock(3);
    CHECK(lock.step(camera) == CameraExposureLock::Warming);
    CHECK(lock.step(camera) == CameraExposureLock::Warming);
    CHECK(camera.automatic && camera.writes == 0);
    CHECK(lock.step(camera) == CameraExposureLock::LockedNow);
    CHECK(!camera.automatic && camera.writes == 1);
    CHECK(lock.step(camera) == CameraExposureLock::Ready);
    CHECK(camera.writes == 1);
    camera.automatic = true;
    CHECK(lock.step(camera) == CameraExposureLock::Failed);
    OldCamera old; CameraExposureLock unsupported(1);
    CHECK(unsupported.step(old) == CameraExposureLock::Failed);
    BrokenCamera broken; CameraExposureLock failure(1);
    CHECK(failure.step(broken) == CameraExposureLock::Failed);
    static_assert(sf::HasAutomaticExposure<Camera>::value);
    static_assert(!sf::HasAutomaticExposure<OldCamera>::value);
    std::cout << "Exposure warmup, lock, loss and legacy backend checks passed\n";
}
