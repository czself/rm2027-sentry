#ifndef REFEREE_HOST_USER_LIB_H
#define REFEREE_HOST_USER_LIB_H
static inline float float_constrain(float x, float lo, float hi)
{
    return x < lo ? lo : x > hi ? hi : x;
}
#endif
