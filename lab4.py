import sys
import matplotlib.pyplot as plt
import matplotlib.patches as patches
import copy

sys.setrecursionlimit(5000)

class Module:
    def __init__(self, name, width, height, pins):
        self.name = name
        self.orig_w = width
        self.orig_h = height
        self.orig_pins = copy.deepcopy(pins)
        self.w = width
        self.h = height
        self.pins = copy.deepcopy(pins)
        
        self.pos = None 
        self.color = 'white'
        self.current_angle = 0

    def set_rotation(self, angle):
        self.current_angle = angle
        
        if angle == 0:
            self.w = self.orig_w
            self.h = self.orig_h
            self.pins = copy.deepcopy(self.orig_pins)
            
        elif angle == 90:
            self.w = self.orig_h
            self.h = self.orig_w
            self.pins = []
            for (px, py) in self.orig_pins:
                new_x = self.orig_h - py
                new_y = px
                self.pins.append((new_x, new_y))
                
        elif angle == 180:
            self.w = self.orig_w
            self.h = self.orig_h
            self.pins = []
            for (px, py) in self.orig_pins:
                new_x = self.orig_w - px
                new_y = self.orig_h - py
                self.pins.append((new_x, new_y))
                
        elif angle == 270:
            self.w = self.orig_h
            self.h = self.orig_w
            self.pins = []
            for (px, py) in self.orig_pins:
                new_x = py
                new_y = self.orig_w - px
                self.pins.append((new_x, new_y))

class Wire:
    def __init__(self, mod1, pin1_idx, mod2, pin2_idx):
        self.mod1 = mod1
        self.pin1_idx = pin1_idx
        self.mod2 = mod2
        self.pin2_idx = pin2_idx
        self.color = 'black'

class VLSI:
    def __init__(self, width, height, modules, wires):
        self.W = width
        self.H = height
        self.modules = modules
        self.wires = wires
        self.assignment = {} 
        self.mod_map = {m.name: m for m in self.modules}
        self.adjacency = {m.name: [] for m in modules}
        for w in wires:
            self.adjacency[w.mod1].append(w.mod2)
            self.adjacency[w.mod2].append(w.mod1)

    def is_valid_pos(self, current_mod, x, y, grid):
        if x + current_mod.w > self.W or y + current_mod.h > self.H:
            return False
        
        for i in range(current_mod.w + 1):
            for j in range(current_mod.h + 1):
                if grid[y+j][x+i] != 0: 
                    return False
        return True

    def count_valid_moves(self, module, grid):
        count = 0
        for x in range(self.W - module.w + 1):
            for y in range(self.H - module.h + 1):
                if self.is_valid_pos(module, x, y, grid):
                    count += 1
        return count

    def select_variable_mrv(self, grid):
        unassigned = [m for m in self.modules if m.name not in self.assignment]
        best_mod = None
        min_moves = float('inf')

        for mod in unassigned:
            moves = self.count_valid_moves(mod, grid)
            if moves == 0: return mod 
            if moves < min_moves:
                min_moves = moves
                best_mod = mod
            elif moves == min_moves:
                 curr_deg = len(self.adjacency[mod.name])
                 best_deg = len(self.adjacency[best_mod.name])
                 if curr_deg > best_deg:
                     best_mod = mod
        return best_mod

    def get_prioritized_positions(self, module, grid):
        valid_positions = []
        for y in range(self.H - module.h + 1):
            for x in range(self.W - module.w + 1):
                if self.is_valid_pos(module, x, y, grid):
                    valid_positions.append((x, y))
        
        neighbors_pos = []
        for neighbor_name in self.adjacency[module.name]:
            if neighbor_name in self.assignment:
                nx, ny = self.assignment[neighbor_name]
                n_mod = self.mod_map[neighbor_name]
                neighbors_pos.append((nx + n_mod.w/2, ny + n_mod.h/2))
        
        if not neighbors_pos:
            cx, cy = self.W / 2, self.H / 2
            valid_positions.sort(key=lambda p: abs((p[0] + module.w/2) - cx) + abs((p[1] + module.h/2) - cy))
        else:
            tx = sum(x for x, y in neighbors_pos) / len(neighbors_pos)
            ty = sum(y for x, y in neighbors_pos) / len(neighbors_pos)
            valid_positions.sort(key=lambda p: abs((p[0] + module.w/2) - tx) + abs((p[1] + module.h/2) - ty))
            
        return valid_positions

    def dfs_route(self, grid, current, target, visited, path, limit):
        if len(path) > limit: return None
        
        cx, cy = current
        if (cx, cy) == target: return path

        visited.add((cx, cy))
        
        directions = [(0, 1), (1, 0), (0, -1), (-1, 0)]
        directions.sort(key=lambda d: abs((cx + d[0]) - target[0]) + abs((cy + d[1]) - target[1]))

        for dx, dy in directions:
            nx, ny = cx + dx, cy + dy

            if 0 <= nx <= self.W and 0 <= ny <= self.H:
                if (nx, ny) not in visited:
                    val = grid[ny][nx]
                    
                    can_pass = False
                    if val == 0: can_pass = True
                    elif val == 1 and (nx, ny) == target: can_pass = True
                    
                    if can_pass:
                        res = self.dfs_route(grid, (nx, ny), target, visited, path + [(nx, ny)], limit)
                        if res: return res
        
        visited.remove((cx, cy))
        return None

    def solve(self):
        grid = [[0] * (self.W + 1) for _ in range(self.H + 1)]
        return self.solve_recursive(grid, [])

    def solve_recursive(self, grid, routed_paths):
        if len(self.assignment) == len(self.modules):
            return self.assignment, routed_paths

        var_module = self.select_variable_mrv(grid)
        if not var_module: return None, None

        possible_angles = [0, 90, 180, 270]

        original_angle = var_module.current_angle

        for angle in possible_angles:
            var_module.set_rotation(angle)
            
            candidates = self.get_prioritized_positions(var_module, grid)
            
            for x, y in candidates:
                self.assignment[var_module.name] = (x, y)
                cells_modified = []

                for i in range(var_module.w + 1):
                    for j in range(var_module.h + 1):
                        if grid[y+j][x+i] == 0:
                            grid[y+j][x+i] = 1
                            cells_modified.append((x+i, y+j))

                valid_placement = True
                new_paths = []
                
                wires_to_route = []
                for w in self.wires:
                    other = None
                    p1, p2 = 0, 0
                    if w.mod1 == var_module.name and w.mod2 in self.assignment:
                        other = w.mod2
                        p1, p2 = w.pin1_idx, w.pin2_idx
                    elif w.mod2 == var_module.name and w.mod1 in self.assignment:
                        other = w.mod1
                        p1, p2 = w.pin2_idx, w.pin1_idx
                    
                    if other:
                        wires_to_route.append((w, other, p1, p2))

                for w_obj, other_name, ps, pe in wires_to_route:
                    m_curr = self.mod_map[var_module.name]
                    m_other = self.mod_map[other_name]
                    pos_c = self.assignment[var_module.name]
                    pos_o = self.assignment[other_name]
                    
                    start = (pos_c[0] + m_curr.pins[ps][0], pos_c[1] + m_curr.pins[ps][1])
                    end = (pos_o[0] + m_other.pins[pe][0], pos_o[1] + m_other.pins[pe][1])
                    
                    dist = abs(start[0]-end[0]) + abs(start[1]-end[1])
                    limit = dist + 10
                    path = self.dfs_route(grid, start, end, set(), [start], limit)
                    
                    if not path:
                        valid_placement = False
                        break
                    
                    new_paths.append((w_obj, path))
                    
                    for px, py in path:
                        if grid[py][px] == 0: 
                            grid[py][px] = 2
                            cells_modified.append((px, py))
                
                if valid_placement:
                    res_a, res_p = self.solve_recursive(grid, routed_paths + new_paths)
                    if res_a: return res_a, res_p

                del self.assignment[var_module.name]
                for cx, cy in cells_modified:
                    grid[cy][cx] = 0 

        var_module.set_rotation(original_angle)
        return None, None

def visualize_solution(solver, paths):
    fig, ax = plt.subplots(figsize=(8, 8))
    ax.set_xlim(-1, solver.W + 1)
    ax.set_ylim(-1, solver.H + 1)
    
    ax.set_xticks(range(solver.W + 1))
    ax.set_yticks(range(solver.H + 1))
    ax.grid(True, which='both', color='lightgrey', linestyle='-', linewidth=0.5)
    ax.set_aspect('equal')
    ax.invert_yaxis() 
    ax.set_title("VLSI Layout (With Rotation)")

    mod_obj_map = {m.name: m for m in solver.modules}
    for name, (x, y) in solver.assignment.items():
        mod = mod_obj_map[name]
        rect = patches.Rectangle((x, y), mod.w, mod.h, 
            linewidth=2, edgecolor='black', facecolor=mod.color, alpha=0.6, zorder=2)
        ax.add_patch(rect)
        
        ax.text(x + mod.w/2, y + mod.h/2, f"{name}", 
                ha='center', va='center', color='black', fontweight='bold', fontsize=9, zorder=3)

        for px, py in mod.pins:
            abs_x, abs_y = x + px, y + py
            circle = patches.Circle((abs_x, abs_y), 0.05, color='black', zorder=10)
            ax.add_patch(circle)

    for wire_obj, path in paths:
        xs = [p[0] for p in path]
        ys = [p[1] for p in path]
        ax.plot(xs, ys, color=wire_obj.color, linewidth=2.5, marker='.', markersize=6, zorder=5, label=f'{wire_obj.mod1}-{wire_obj.mod2}')

    plt.tight_layout()
    plt.show()

def read_file():
    graph_size=None
    modules=[]
    pins=[]
    wires=[]
    module_name=None
    module_w=None
    module_h=None
    module_p=None

    with open('graph.txt', 'r') as graph:
        m=0
        p=0
        w=0
        c=0
        for line in graph:
            l=line.strip().split(' ')
            if not l or l[0] == '': continue
            if c==0:
                graph_size=(int(l[0]), int(l[1]))
            elif c==1:
                m=int(l[0])
                w=int(l[1])
            elif p>0:
                pins.append((int(l[0]), int(l[1])))
                p-=1
                if p==0:
                    modules.append(Module(module_name, module_w, module_h, pins))
                    pins=[]
                    m-=1
            elif m>0:
                module_name=l[0]
                module_w=int(l[1])
                module_h=int(l[2])
                module_p=int(l[3])
                p=module_p
            elif w>0:
                wires.append(Wire(l[0], int(l[1]), l[2], int(l[3])))
                w-=1
            c+=1
    solver=VLSI(graph_size[0], graph_size[1], modules, wires)
    return solver

def main():
    assignment = None
    paths = None
    
    solver = read_file()
    
    print("Starting...")
    assignment, paths = solver.solve()

    if assignment:
        print("Solution found!")
        visualize_solution(solver, paths)
    else:
        print("Solution not found!")

if __name__ == "__main__":
    main()