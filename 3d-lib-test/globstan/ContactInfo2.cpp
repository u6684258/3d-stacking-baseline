#include "ContactInfo.h"

ContactInfo::ContactInfo(const Block_3* b1, const Block_3* b2, bool is_side_contact) : b1(b1), b2(b2){ //this contructor is used for transform
    this->is_side_contact = is_side_contact;
}
ContactInfo::ContactInfo(const Block_3* b1, const Block_3* b2, std::vector<Point_3> manifold, bool is_side_contact, const Vector_3* b1_dummy_normal) : b1(b1), b2(b2), manifold(manifold)
{
        this->is_side_contact = is_side_contact;
        //calculate b1vecs:
        /*
           std::cout << " b1 centroid: " << b1->comp_centroid_vec() << std::endl;
           std::cout << " b2 centroid: " << b2->comp_centroid_vec() << std::endl;
           std::cout << "create Contact Info " << std::endl;
           for (int i = 0; i < manifold.size(); ++i)
            std::cout << "contact pts: " << manifold[i] << std::endl;
         */
        this->b1_centroid = b1->comp_centroid();
        this->b2_centroid = b2->comp_centroid();

        if (b2->id < 0)
        {
                //Find plane equations of the manifold
                if (manifold.size() == 1 && b2->id == -2 && NULL != b1_dummy_normal ) // one dummy support // unsupportedvertex could also be one..
                {
                        Vector_3 n1 = b1_centroid - manifold[0]; //NOTE: assert: manifold[0] is the orthongoal projection of centroid to the plane.
                        n1 = n1/ std::sqrt(n1*n1);
                        //std::cout << " normal " << n1 << std::endl;
                        b1vecs.push_back(n1);
                        b2vecs.push_back(-n1);
                }
                // created for unspported vertices.
                else if (b2->id == -2)
                {
                    b1vecs.push_back(-*b1_dummy_normal); //NOTE: the normal of a facet is pointing outwards. Therefore, the normal of the supported facet is different from the normal of the recated surface.
                    b2vecs.push_back((*b1_dummy_normal));
                }
                else
                {
                        Point_3 p1 = manifold[0];
                        Point_3 p2 = manifold[1];
                        Point_3 p3 = manifold[2];
                        Plane_3 plane(p1, p2, p3);

                        Point_3 proj = plane.projection(b1_centroid);

                        Vector_3 n = CGAL::cross_product(p2-p1, p3-p1);
                        Vector_3 n1 = b1_centroid -proj;
                        n = n / std::sqrt(n*n);
                        if (n * n1 < 0)
                        {
                                n = -n;
                        }

                        b1vecs.push_back(n); // since we need the support-force, then it should be in the reverse direction of its surface normal.
                        //std::cout << "calculated normal: " << n << " " << std::endl;
                        b2vecs.push_back(-n);
                }
                if (b2->id == -2 || is_side_contact) //do not count the dummy support at the vertices as well.
                {
                        //ignore friction.
                        b1vecs.push_back(Vector_3(0,0,0));
                        b2vecs.push_back(Vector_3(0,0,0));
                        b1vecs.push_back(Vector_3(0,0,0));
                        b2vecs.push_back(Vector_3(0,0,0));
                }
                else
                {
                        Vector_3 tk1 = manifold[3] - manifold[0];
                        tk1 = tk1 / std::sqrt(tk1*tk1);
                        b1vecs.push_back(tk1);
                        b2vecs.push_back(-tk1);

                        Vector_3 tk2 = manifold[1] - manifold[0];
                        tk2 = tk2 / std::sqrt(tk2*tk2);
                        b1vecs.push_back(tk2);
                        b2vecs.push_back(-tk2);
                }
                return;
        }

        //calculate normal vector. normal vector always pointing to the centroid....
        Vector_3 n  = CGAL::cross_product(manifold[1] - manifold[0], manifold[2] - manifold[0]);
        n = n / std::sqrt(n*n);
        //std::cout << "fabs: " << fabs(n[2]) <<  std::endl;
        //if (fabs(fabs(n[2]) - 1) < 0.001 )
        //n = Vector_3(n[0],n[1], 0.99999999999987720933);
        //n = Vector_3(0,0,1);


        //naively determine normal direction.
        Vector_3 b1_to_b2 = b2_centroid - b1_centroid;
        //if (n[2] != 0)
        if (fabs(n[2]) > 1e-4)
        {
                if ( b1_to_b2[2] * n[2] > 0)
                {
                        //normal direction
                        b1vecs.push_back(-n);
                        b2vecs.push_back(n);


                }
                else
                {
                        b1vecs.push_back(n);
                        b2vecs.push_back(-n);
                }
        }
        else
        //if (n[0] != 0)
        if (fabs(n[0]) > 1e-4)
        {
                if ( b1_to_b2[0] * n[0] > 0)
                {
                        b1vecs.push_back(-n);
                        b2vecs.push_back(n);
                }
                else
                {
                        b1vecs.push_back(n);
                        b2vecs.push_back(-n);
                }
        }
        else
        //if (n[1] != 0)
        if (fabs(n[1]) > 1e-4)
        {
                if ( b1_to_b2[1] * n[1] > 0)
                {
                        b1vecs.push_back(-n);
                        b2vecs.push_back(n);
                }
                else
                {
                        b1vecs.push_back(n);
                        b2vecs.push_back(-n);
                }
        }


        //tk1, as long as b1 and b2 have opposite firection direction.
        //tk should be along the edge
        // Debug Zone....
        if (is_side_contact)
        {
            //std::cout << "side support " << std::endl;
            b1vecs.push_back(Vector_3(0,0,0));
            b2vecs.push_back(Vector_3(0,0,0));
            b1vecs.push_back(Vector_3(0,0,0));
            b2vecs.push_back(Vector_3(0,0,0));
        }
        else
        {

            int ind = manifold.size() < 4 ? 2 : 3;

            Vector_3 tk1 = manifold[ind] - manifold[0];
            tk1 = tk1 / std::sqrt(tk1*tk1);

            b1vecs.push_back(tk1);
            b2vecs.push_back(-tk1);

            Vector_3 tk2 = manifold[1] - manifold[0];

            tk2 = tk2 / std::sqrt(tk2*tk2);
            b1vecs.push_back(tk2);
            b2vecs.push_back(-tk2);
    }

}
