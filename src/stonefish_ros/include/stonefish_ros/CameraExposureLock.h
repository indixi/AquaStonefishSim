// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <type_traits>
#include <utility>

namespace sf
{
template<class Camera, class = void>
struct HasAutomaticExposure : std::false_type {};

template<class Camera>
struct HasAutomaticExposure<Camera, std::void_t<
    decltype(std::declval<Camera&>().setAutomaticExposure(false)),
    decltype(std::declval<const Camera&>().getAutomaticExposure())>> : std::true_type {};

// Called only from the render-thread image callback. Keep the adapted GPU
// exposure texture intact; disabling adaptation freezes that calibrated value.
class CameraExposureLock
{
public:
    enum Result { Warming, LockedNow, Ready, Failed };
    explicit CameraExposureLock(unsigned int warmupFrames) : remaining(warmupFrames) {}

    template<class Camera>
    Result step(Camera& camera)
    {
        if constexpr(!HasAutomaticExposure<Camera>::value)
            return Failed;
        else
        {
            if(locked)
                return camera.getAutomaticExposure() ? Failed : Ready;
            if(remaining > 0 && --remaining > 0)
                return Warming;
            camera.setAutomaticExposure(false);
            if(camera.getAutomaticExposure())
                return Failed;
            locked = true;
            return LockedNow; // Drop this frame; publish only subsequent frames.
        }
    }
private:
    unsigned int remaining;
    bool locked = false;
};
}
