# APSP Block Dijkstra

All-pairs shortest paths on a grid, computed block by block. The grid is cut into blocks of 3×3 cells (blocks of 4×4 and 5×5 cells are tested as well). The distances inside every possible block are computed once and kept in a small database. The search then moves over blocks instead of single cells. This repository holds the code of the paper

> Fuchkina, E., Schneider, S., & Bielik, M. (2022). **Blocked All-Pairs Shortest Paths Dijkstra for Accelerating Grid-based Spatial Analysis.** *Proceedings of the 13th Space Syntax Symposium*, Bergen. [Full text](https://www.researchgate.net/publication/413793281_Blocked_All-Pairs_Shortest_Paths_Dijkstra_for_Accelerating_Grid-based_Spatial_Analysis)

The search over blocks with a database of precomputed blocks was introduced as **Block A\*** by Yap, Burch, Holte and Schaeffer (2011) for one path between two cells. This work tests it for all pairs of cells with Dijkstra's algorithm, measures the gain in time, and compares the betweenness maps that different shortest paths on the 8-neighbour grid give. The paths built by blocks are more spread, each block size generating its own path geometry.

![Betweenness of one floor plan, counted in six ways: over the paths stored by three solvers, by Brandes, over ranges, and over any-angle paths](docs/images/betweenness.svg)

**[Draw a plan](https://fesmcr.github.io/APSPBlockDijkstra/)** · **[Block database](https://fesmcr.github.io/APSPBlockDijkstra/tiles.html)** · **[Step by step](https://fesmcr.github.io/APSPBlockDijkstra/steps.html)**

[![Watch the video on YouTube](https://img.youtube.com/vi/UqF9PdYX8nI/maxresdefault.jpg)](https://youtu.be/UqF9PdYX8nI)

▶ **[Watch the video on YouTube](https://youtu.be/UqF9PdYX8nI)**


## The idea

### Blocks

The grid is cut into blocks, for example of 3×3 cells. The nine cells of such a block, read as bits (a wall is 1), give the number of the block.

![A block of 3×3 cells, its nine bits and its number](docs/images/block-bits.svg)

A plan becomes a small table of such numbers.

![A floor plan as numbers of its 3×3 blocks](docs/images/plan-blocks.svg)

### The local distance database

A block of 3×3 cells has only 512 possible patterns of walls. For each pattern, the shortest distances between its nine cells are computed in advance and stored as a 9×9 table. This is the **Local Distance Database (LDDB)** of Block A* (Yap et al. 2011). In this work, the table holds all cells of a block, not only the cells on its border. The search is tested for all pairs of cells, as centralities such as closeness and betweenness require, so every cell is a start and an end of paths.

![Shortest paths inside one block and its table of distances](docs/images/block-paths.svg)

Many patterns are rotations or mirror images of each other. One table is enough for all of them: the cells are only read in a different order. So the database keeps 102 blocks instead of 512.

![A block, its rotations and its mirror images share one table](docs/images/block-symmetry.svg)

| Block | Patterns | Stored |
|---|---|---|
| 3×3 | 512 | 102 |
| 4×4 | 65 536 | 8 548 |
| 5×5 | 33 554 432 | 4 211 744 |

The tables of the 3×3 block are stored in the library. The tables of the 4×4 block are computed when the library first needs them; this takes a fraction of a second. The 5×5 database would take several gigabytes, so only the tables of the blocks that a plan contains are computed.

### Dijkstra over blocks

Block A* looks for one path and is led towards its goal. With all pairs there is no single goal, so the search is Dijkstra's. As in Block A*, its queue holds blocks, not cells.

1. The start block takes its distances from the database.
2. The nearest block leaves the queue. Its distances are pushed over its borders into the eight blocks around it. Inside a neighbour, they spread through the table of that neighbour.
3. A neighbour that got shorter distances joins the queue.

One run gives the distances from all free cells of the start block at once. A block whose cells are split by a wall (a *disconnected* block) can be reached from two sides, so it may be expanded again.

![One step of the search: the expanded block, the queue of blocks and the distances so far](docs/images/blocked-dijkstra-step.svg)

## Speed

`BlockDijkstra.Example` runs the classical and the blocked solver on a small plan (30 × 18 m, cells of 0.4 m, 3125 free cells), each on one thread:

<img src="docs/images/example-plan.svg" align="left" width="236" alt="The plan of the example: three rooms along a corridor and a hall with two free-standing walls">

| Block | Blocks | Disconnected | Classical, s | Blocked, s | Speed-up |
|---|---|---|---|---|---|
| 3×3 | 375 | 6 | 1.53 | 0.30 | 5.1× |
| 4×4 | 228 | 10 | 1.53 | 0.35 | 4.4× |
| 5×5 | 135 | 15 | 1.53 | 0.35 | 4.4× |

The times are the best of 7 runs. The classical solver does the same work for every block size, so it has one time. The blocked solver is about 4 to 5 times faster on this plan. The paper reports 4.5 times on average for two floor plans of 4 884 and 10 787 cells. The gain is smaller when a plan has many disconnected blocks, as in a maze.

The interactive page times both solvers in the browser and shows the best of several runs of each. There the classical Dijkstra works on flat arrays, and the gain is about 1.5 times on the opening plan.

## Paths and betweenness

On the 8-neighbour grid, many paths between two cells have exactly the same length. A solver stores one of them for every pair, and which one depends on the method and on the size of the block. Betweenness counted over the stored paths therefore differs from solver to solver: the upper row of the picture at the top of this page.

The lower row shows other ways to count:

- **Brandes betweenness.** Every pair shares 1 among all its equal shortest paths (Brandes 2001). The paths are counted during the Dijkstra run itself, or afterwards from the distances.
- **Range betweenness.** Every pair adds 1 to every cell of its range: all cells that lie on any of its shortest paths.
- **Any-angle paths, rasterised to the grid.** Every pair adds 1 to the cells its any-angle path passes. This map is probably closer to how a person would walk. It is computed on the interactive page, not in the library.

For comparison, the same counts on a larger plan, an office floor of 4 531 free cells, computed with the library, with blocks of 4×4 and 5×5 as well:

![Betweenness of an office floor: the stored paths of the classical Dijkstra, of Floyd–Warshall and of blocks of 3×3, 4×4 and 5×5, then Brandes betweenness, range betweenness and any-angle paths](docs/images/betweenness-office.svg)

All of these are still paths on a grid, so betweenness computed this way is almost always a rough approximation.

## Usage

**Interactive pages.** [Draw a plan](https://fesmcr.github.io/APSPBlockDijkstra/): draw walls, watch the numbers of the blocks change, and compare the maps of closeness and betweenness. [Block database](https://fesmcr.github.io/APSPBlockDijkstra/tiles.html): all 512 blocks; click one to see its rotations, its mirror images and its table. [Step by step](https://fesmcr.github.io/APSPBlockDijkstra/steps.html): the search on a small grid, one block per step. The pages use the 3×3 database of this repository.

**Command line.** Requires the [.NET 8 SDK](https://dotnet.microsoft.com/download).

```
dotnet run -c Release --project src/BlockDijkstra.Example
```

The program runs the classical and the blocked solver for the blocks 3×3, 4×4 and 5×5, checks that the distances are equal and prints the times. The plan and the cell size are set at the top of [Program.cs](src/BlockDijkstra.Example/Program.cs).

**Library.**

```csharp
var walls = new List<Segment2d> { new Segment2d(0, 0, 30, 0), /* ... */ };
var grid = new TiledGrid(walls, null, new Point2d(1, 1), cellSize: 0.4, tileDim: 3);

ApspResult blocked = BlockedApspDijkstra.Run(grid);         // distances and paths between all free cells
ApspResult classic = ClassicApspDijkstra.Run(grid);         // the same distances, the classical way

float[] closeness = Closeness.Compute(blocked, grid);
float[] betweenness = NextPathBetweenness.Compute(blocked, grid);   // over the stored paths
float[] brandes = BrandesBetweenness.Compute(blocked, grid);        // every pair shares 1 among all its equal shortest paths
float[] ranges = BooleanBetweennessOptimized.Compute(blocked, grid);   // every pair adds 1 to every cell of its range
List<int> path = blocked.GetPath(from, to);                 // cells, from `to` back to `from`
```

The point `(1, 1)` is any point of the walkable area: the grid is filled from it.

**The database.** `BlockDijkstra.TileGen` computes the tables from scratch:

```
dotnet run -c Release --project src/BlockDijkstra.TileGen -- 3 --out tables
```

With `4` instead of `3` it writes the tables of the 4×4 block, which the repository does not store.

## Repository

| | |
|---|---|
| `src/BlockDijkstra.Core` | the library: the grid, the database, the solvers (blocked, classical Dijkstra, Floyd–Warshall) and the centralities (closeness; betweenness over stored paths, over ranges, and by Brandes 2001) |
| `src/BlockDijkstra.Example` | the console program |
| `src/BlockDijkstra.TileGen` | the generator of the database |
| `docs/` | the interactive pages (GitHub Pages) and the pictures |
| `docs/js/engine.js` | the solvers of the pages in JavaScript: the blocked search for the 3×3 block, the classical Dijkstra, Floyd–Warshall, and Block A* with an any-angle database (Yap et al. 2011) |

In the code a block is called a *tile*.

**The number of a block.** The bits are read from the most significant one. Cell 0 is the top-left cell of the block, cell 8 the bottom-right one. The tables depend on this order.

**The files of the database.** Each file is an `int32` count followed by the values, little-endian: `tiles_NxN` (pattern → index of its stored block), `tiles_mod_NxN` (pattern → its rotation or mirror), `tiles_reduced_NxN` (the stored patterns), `tiles_dist_NxN` and `tiles_next_NxN` (the tables of distances and of paths).

## References

- Dijkstra, E. W. (1959). A note on two problems in connexion with graphs. *Numerische Mathematik* 1, 269–271.
- Brandes, U. (2001). A faster algorithm for betweenness centrality. *Journal of Mathematical Sociology* 25(2), 163–177.
- Yap, P., Burch, N., Holte, R. C., & Schaeffer, J. (2011). Block A*: database-driven search with applications in any-angle path-planning. *Twenty-Fifth AAAI Conference on Artificial Intelligence*.

## How to cite

To cite this work:

```bibtex
@inproceedings{fuchkina2022blocked,
  author    = {Fuchkina, Ekaterina and Schneider, Sven and Bielik, Martin},
  title     = {Blocked All-Pairs Shortest Paths Dijkstra for Accelerating Grid-based Spatial Analysis},
  booktitle = {Proceedings of the 13th Space Syntax Symposium},
  address   = {Bergen, Norway},
  year      = {2022}
}
```

## License

The code is under the [MIT License](LICENSE).
