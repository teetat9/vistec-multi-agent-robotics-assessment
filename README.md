# VISTEC Multi-Agent Robotics Assessment

## Structure

| Folder | Task |
|---|---|
| `01_path_planning/` | A* path planning |
| `02_area_coverage/` | Area coverage |
| `03_local_mapping/` | Local mapping |
| `04_multi_agent_cooperation/` | Multi-agent cooperation |

### 1. Clone the repository

```bash
git clone https://github.com/teetat9/vistec-multi-agent-robotics-assessment.git
cd vistec-multi-agent-robotics-assessment
```

### 2. Create the Conda environment

```bash
conda env create -f environment.yaml
```

### 3. Activate the environment

```bash
conda activate multi-agent-robotics
```

## Running the Demonstrations

### 1. Single-Agent Path Planning

```bash
python 01_path_planning/astar.py
```

Implementation of the A* algorithm using Manhattan distance for path planning in a four-connected occupancy-grid environment.

### 2. Single-Agent Area Coverage

```bash
python 02_area_coverage/coverage.py
```

Implementation of an area coverage algorithm to systematically visit all reachable free cells while avoiding obstacles.

### 3. Multi-Agent Information Sharing

```bash
python 03_local_mapping/local_mapping.py
```

Implementation of how each robot agent get its local information while sharing its own knowledge to another agent within its communication range.

### 4. Multi-Agent Market-Based Mechanism Simulation

```bash
python 04_multi_agent_cooperation/cooperation.py
```

Implementation of the Market-Based (Auction) Protocol. Simulating how robot agents compete and find the lowest cost for the system to perform.
