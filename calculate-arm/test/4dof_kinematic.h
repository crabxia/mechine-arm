#ifndef DOF4_KINEMATIC_H
#define DOF4_KINEMATIC_H

class DOF4Kinematic
{
private:


public:
    struct Joint6D_t
    {
        Joint4D_t()
        = default;

        Joint6D_t(float a1, float a2, float a3, float a4, float a5, float a6)
            : a{a1, a2, a3, a4, a5, a6}
        {}

        float a[6];
    }


}


#endif