#ifndef FPAIR_H
#define FPAIR_H

#ifndef BASIC_TYPES_H
#include "../basic.h"
#endif


struct FPair
{
    const Facet* side_f;
    const Facet* base_f;
    bool is_single; //true when f2 is Null;
    FPair(){}
    FPair(const Facet* base_f)
    {
        this->base_f = base_f;
        is_single = true;
    }
    FPair(const Facet* base_f, const Facet* side_f)
    {
        this->base_f = base_f;
        this->side_f = side_f;
        is_single = false;
    }
    void create_fpair(const Facet* base_f)
    {
        this->base_f = base_f;
        is_single = true;
    }
    void create_fpair(const Facet* base_f, const Facet* side_f)
    {
        this->base_f = base_f;
        this->side_f = side_f;
        is_single = false;
    }

};

inline FPair transform_fpair_single(const Facet* f)
{
    return FPair(f);
}

#endif
