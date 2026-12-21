#ifndef STATECACHE_H
#include "../Block_3.h"
#include "../GeoUtil.h"
#include "../Pose.h"
#include "../globstan/GlobalStabilityS.h"
#include "../globstan/Weakspot.h"
#include "../globstan/PWRegion.h"
#include "../globstan/ContactInfo.h"

class StateCache
{

public:
    typedef SMeshLib::PropertyMap<const Block_3*, ContactInfo*> BlockContactInfoMap;

    BlockContactInfoMap block_cinfo_m;
    std::list<Block_3*>& placed_blocks_l;
    std::list<ContactInfo*>& contact_info_list; //could be two contacts between objects.
    std::list<PWRegion>& pwr_l;
    const static int iteration;

    StateCache(std::list<Block_3*>& placed_blocks_l, std::list<ContactInfo*>& contact_info_list, std::list<PWRegion>& pwr_l):placed_blocks_l(placed_blocks_l), contact_info_list(contact_info_list), pwr_l(pwr_l)
    {
        for (std::list<ContactInfo*>::iterator cinfo_it = contact_info_list.begin(); cinfo_it != contact_info_list.end(); ++cinfo_it)
        {
            block_cinfo_m.setValue((*cinfo_it)->b1, *cinfo_it);
        }
    };
    bool adjust(Block_3* awb, const Facet* awb_f, const Vector_3& awb_f_n, const Facet* spting_f, const PWRegion& pwr, Vector_3& adj_vec_o) const;
};

#endif
