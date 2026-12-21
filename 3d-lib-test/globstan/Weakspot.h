#ifndef WEAKSPOT_H
#define WEAKSPOT_H
#ifndef BASIC_TYPES_H
#include "../basic.h"
#endif
struct Weakspot
{
    Point_3 weak_point; //do not use it. this weak_point can be the result of the rotation of the orginal point.
    int index; //index in the uncovered points vec of the facet;
    double magnititude;
    //Weakspot(Point_3 weak_point, double magnititude, int index);
    Weakspot(int index, double magnititude);
    Weakspot(){};

};
#endif
