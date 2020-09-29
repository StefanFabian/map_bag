//
// Created by stefan on 12.08.24.
//

#ifndef MAP_BAG_EXCEPTIONS_HPP
#define MAP_BAG_EXCEPTIONS_HPP

#include <stdexcept>

namespace map_bag
{

class MapBagException : public std::runtime_error
{
public:
  using runtime_error::runtime_error;
};

class ResolutionError : public std::runtime_error
{
public:
  using runtime_error::runtime_error;
};

class FrameError : public std::runtime_error
{
public:
  using runtime_error::runtime_error;
};
} // namespace map_bag

#endif // MAP_BAG_EXCEPTIONS_HPP
