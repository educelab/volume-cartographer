# Graph processing

[TOC]

Volume Cartographer is integrated with the 
[smgl](https://github.com/educelab/smgl) graph processing library. All 
nodes can be found in the `VC::graph` library.

## Initializing the graph processing system

Include `vc/graph.hpp` and call volcart::RegisterNodes() before doing anything:

```{.cpp}
#include <vc/graph.hpp>

int main()
{
    volcart::RegisterNodes();
}
```

## Cached results

A render saved in a Volume Package caches each node's results next to its 
`graph.json`: meshes as OBJ files and UV maps as `.uvm` files. Renders saved by 
older versions still load. Their `.uvm` files use version 1 of the format, 
which stores one UV per vertex:

- The flattening nodes (volcart::ABFNode and 
  volcart::OrthographicFlatteningNode) convert it using the mesh cached beside 
  it.
- The rotate, flip and align UV map nodes have no mesh when they load, so they 
  ignore it and compute the UV map again the next time they run.

Saving the graph again writes version 2 files.

## Building a graph

See 
[RenderGraphsExample.cpp](https://gitlab.com/educelab/volume-cartographer/-/tree/develop/examples/src/RenderGraphsExample.cpp)
for an example of how to build a render graph.