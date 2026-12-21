#ifndef MULTI_ARRAY_IO_H
#define MULTI_ARRAY_IO_H


template <typename Array>
inline void print(std::ostream& os, const Array& A)
{
  typename Array::const_iterator i;
  os << "[";
  for (i = A.begin(); i != A.end(); ++i) {
  	print(os, *i);
 if (boost::next(i) != A.end())
      os << "  ,  ";
  }
  os << "]\n";
}
template<> void print<double>(std::ostream& os, const double& x)
{
	  os << x;
}

#endif
