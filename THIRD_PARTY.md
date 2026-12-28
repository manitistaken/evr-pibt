# Third-party work

Nothing below is copied into this repository except as stated.

| Work | Version | Licence | Use here |
|---|---|---|---|
| [Lifelong LaCAM](https://github.com/allegorywrite/lllg), Arita and Okumura, SoCS 2026, doi:10.1609/socs.v19i1.43067 | ae7d1bb | MIT text, © AIST | fetched by `baselines/build.sh`; `baselines/patches/lacam.patch` contains a few of its lines (`licences/lacam.txt`) |
| [argparse](https://github.com/p-ranav/argparse), Pranav Srinivas Kumar | d924b84 | MIT | fetched as a part of Lifelong LaCAM |
| [RHCR](https://github.com/Jiaoyang-Li/RHCR), Li et al., AAAI 2021, doi:10.1609/aaai.v35i13.17344 | d009a3b | USC research licence, non-profit use only | fetched by `baselines/build.sh`; `baselines/patches/rhcr.patch` is **under the RHCR licence** (`licences/rhcr.md`), not MIT |
| [MovingAI maps](https://movingai.com/benchmarks/mapf/), Stern et al., SoCS 2019, doi:10.1609/socs.v10i1.18510 | downloaded 2026-11-26 | see the site | downloaded by `scripts/fetch_maps.sh`; only map names, sizes and checksums are stored |
| Mersenne Twister (mt19937ar), Matsumoto and Nishimura | 2002 | BSD 3-clause | `src/pyrandom.h` is a translation (`licences/mt19937ar.txt`) |
| CPython `random` | 3.11 | PSF licence | `src/pyrandom.h` follows its `sample`, `randrange` and seeding (`licences/python.txt`) |
| PIBT, Okumura et al., Artificial Intelligence 310, 2022, doi:10.1016/j.artint.2022.103752 | | | own implementation |

## Changes to the baselines

**Lifelong LaCAM.** (1) The tie-break between agents of equal priority is computed once per goal and not at every step,
as PIBT prescribes. This is the only change that affects planning. (2) When an agent has used up its goal list, the list
starts again. (3) Every step is written to a file at once, so that a stopped run can be evaluated. The original runs on
the benchmark grids and the hand-built graphs did not yet have (3), so stopped runs there have no result.

**RHCR.** (1) After a timeout, the repair step allowed two agents to swap across an edge; now one of them waits. (2) A
scenario that reads MovingAI maps and goal lists and writes every step. It counts congestion and does not stop because
of it. (3) A small driver, `grid_main.cpp`, that needs only the header files of Boost.
