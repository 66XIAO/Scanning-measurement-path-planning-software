import math
import random

import numpy as np

from config import DEFAULT_ABC_CONFIG, DEFAULT_MSCGA_CONFIG


def point_distance(p1, p2):
    return math.sqrt(
        (p1.X() - p2.X()) ** 2 +
        (p1.Y() - p2.Y()) ** 2 +
        (p1.Z() - p2.Z()) ** 2
    )


def build_distance_matrix(points):
    return _euclidean_distance_matrix(_coordinates(points))


def _coordinates(points):
    if isinstance(points, np.ndarray):
        coords = np.asarray(points, dtype=float)
    else:
        coords = np.array([(p.X(), p.Y(), p.Z()) for p in points], dtype=float).reshape(-1, 3)
    if coords.ndim != 2 or coords.shape[1] != 3 or not np.isfinite(coords).all():
        raise ValueError("Path points must have three finite coordinates")
    return coords


def _euclidean_distance_matrix(coords):
    # Avoid a temporary NxNx3 array while preserving accuracy for translated points.
    n = len(coords)
    distances = np.empty((n, n))
    block = min(n, 128)
    if block == 0:
        return distances
    scratch = np.empty((block, n))
    x, y, z = coords.T
    try:
        with np.errstate(over="raise", invalid="raise"):
            for start in range(0, n, block):
                end = min(start + block, n)
                rows = distances[start:end]
                delta = scratch[:end - start]
                np.subtract(x[start:end, None], x, out=rows)
                np.square(rows, out=rows)
                for axis in (y, z):
                    np.subtract(axis[start:end, None], axis, out=delta)
                    np.square(delta, out=delta)
                    rows += delta
                np.sqrt(rows, out=rows)
    except FloatingPointError as exc:
        raise ValueError("Path coordinates exceed the supported distance range") from exc
    return distances


def calculate_path_length(path, dist_matrix):
    total_length = 0.0
    for i in range(len(path) - 1):
        total_length += dist_matrix[path[i]][path[i + 1]]
    return total_length


def solve_sequential_open_path(points):
    return list(range(len(points))), build_distance_matrix(points)


def solve_greedy_open_path(points):
    dist_matrix = build_distance_matrix(points)
    n = len(dist_matrix)
    if n == 0:
        return [], dist_matrix
    visited = np.zeros(n, dtype=bool)
    path = [0]
    visited[0] = True
    for _ in range(n - 1):
        next_point = int(np.argmin(np.where(visited, np.inf, dist_matrix[path[-1]])))
        path.append(next_point)
        visited[next_point] = True
    return path, dist_matrix


def run_abc_solver(points, config=None, cancel_event=None):
    import ABC

    cfg = config or DEFAULT_ABC_CONFIG
    conf = ABC.TSPConfig(
        points=points,
        FOOD_NUMBER=cfg.food_number,
        LIMIT=cfg.limit,
        MAXIMUM_EVALUATION=cfg.maximum_evaluation,
        SHOW_PROGRESS=cfg.show_progress,
        RANDOM_SEED=cfg.random_seed,
        SEED=cfg.seed,
        CLOSED_TOUR=cfg.closed_tour,
        angle_threshold_deg=cfg.angle_threshold_deg,
        weights=cfg.weights,
        VISUALIZE=cfg.visualize,
        VIS_SAVE_DIR=cfg.vis_save_dir,
        VIS_INTERVAL_EVALS=cfg.vis_interval_evals,
        PLOT_HISTORY=cfg.plot_history,
    )

    abc = ABC.ABC_TSP3D(conf, cancel_event=cancel_event)
    return abc.run()


# ---------------------------------------------------------------------------
# MSCGA — Multi-Strategy Combined Genetic Algorithm
# ---------------------------------------------------------------------------

def _mscga_path_total(path, dist_matrix, closed=False):
    total = sum(dist_matrix[path[i], path[i + 1]] for i in range(len(path) - 1))
    if closed:
        total += dist_matrix[path[-1], path[0]]
    return total


def _mscga_generate_population(pop_size, num_cities):
    base = list(range(num_cities))
    return [random.sample(base, num_cities) for _ in range(pop_size)]


# -- Crossover operators ----------------------------------------------------

def _mscga_ordered_crossover(p1, p2):
    start, end = sorted(random.sample(range(len(p1)), 2))
    end += 1
    segment = p1[start:end]
    reserved = set(segment)
    fill = [city for city in p2[end:] + p2[:end] if city not in reserved]
    split = len(p1) - end
    return fill[split:] + segment + fill[:split]


def _mscga_pmx_crossover(p1, p2):
    start, end = sorted(random.sample(range(len(p1)), 2))
    end += 1
    segment = p1[start:end]
    mapping = dict(zip(segment, p2[start:end]))
    outside = []
    for city in p2[:start] + p2[end:]:
        while city in mapping:
            city = mapping[city]
        outside.append(city)
    return outside[:start] + segment + outside[start:]


def _mscga_cycle_crossover(p1, p2):
    child = p1[:]
    positions = {city: index for index, city in enumerate(p2)}
    visited = [False] * len(p1)
    use_second_parent = False
    for start in range(len(p1)):
        if visited[start]:
            continue
        index = start
        while not visited[index]:
            visited[index] = True
            if use_second_parent:
                child[index] = p2[index]
            index = positions[p1[index]]
        use_second_parent = not use_second_parent
    return child


# -- Mutation operators -----------------------------------------------------

def _mscga_scmutation(ind, rate):
    if random.random() < rate:
        s, e = sorted(random.sample(range(len(ind)), 2))
        seg = ind[s:e + 1]
        random.shuffle(seg)
        ind[s:e + 1] = seg
    return ind


def _mscga_swap_mutation(ind, rate):
    if random.random() < rate:
        i, j = random.sample(range(len(ind)), 2)
        ind[i], ind[j] = ind[j], ind[i]
    return ind


def _mscga_inversion_mutation(ind, rate):
    if random.random() < rate:
        s, e = sorted(random.sample(range(len(ind)), 2))
        ind[s:e + 1] = ind[s:e + 1][::-1]
    return ind


def _mscga_insertion_mutation(ind, rate):
    if random.random() < rate and len(ind) > 1:
        pos = random.randint(0, len(ind) - 1)
        city = ind.pop(pos)
        new_pos = random.randint(0, len(ind) - 1)
        ind.insert(new_pos, city)
    return ind


def _mscga_adaptive_mutation(ind, rate, gen, max_gen):
    adaptive_rate = rate * (1 - gen / max_gen)
    return _mscga_swap_mutation(ind, adaptive_rate)


# -- 2-opt local search ----------------------------------------------------

def _mscga_two_opt(path, dist_matrix, cancel_event=None):
    best = np.array(path, dtype=np.intp)
    edge_count = len(best) - 1
    while True:
        starts, ends = best[:-1], best[1:]
        costs = dist_matrix[starts, ends]
        for first in range(0, edge_count - 2, 16):
            if cancel_event is not None and cancel_event.is_set():
                return best.tolist()
            left = np.arange(first, min(first + 16, edge_count - 2))[:, None]
            right = np.arange(first + 2, edge_count)
            new_cost = (dist_matrix[starts[left], starts[right]] +
                        dist_matrix[ends[left], ends[right]])
            improvements = (right >= left + 2) & (new_cost < costs[left] + costs[right])
            if improvements.any():
                # Preserve the original row-major first-improving move.
                row, col = divmod(int(improvements.argmax()), len(right))
                i, j = first + row + 1, int(right[col]) + 1
                best[i:j] = best[i:j][::-1]
                break
        else:
            return best.tolist()


# -- Main entry point -------------------------------------------------------

def run_mscga_solver(points, config=None, closed_tour=False, cancel_event=None):
    """Run the MSCGA solver on a list of gp_Pnt points.

    Parameters
    ----------
    points : list of gp_Pnt
    config : MSCGAConfig or None
    closed_tour : bool
        If True, optimises a closed loop (TSP); otherwise an open path.

    Returns
    -------
    dict with keys ``best_tour`` (list of int), ``best_length`` (float),
    and ``history`` (dict of per-generation stats).
    """
    if cancel_event is not None and cancel_event.is_set():
        return None
    cfg = config or DEFAULT_MSCGA_CONFIG
    coords = _coordinates(points)
    n = len(coords)
    if n == 0:
        raise ValueError("MSCGA needs at least one path point")
    pop_size, generations = cfg.pop_size, cfg.generations
    if any(isinstance(value, bool) or not isinstance(value, (int, np.integer)) or value < 1
           for value in (pop_size, generations)):
        raise ValueError("MSCGA population and generation counts must be positive integers")
    if n == 1:
        return {"best_tour": np.array([0]), "best_length": 0.0,
                "history": {"generations": [], "current_distance": [], "best_distance": []}}

    dist_matrix = _euclidean_distance_matrix(coords)
    crossover_rate = cfg.crossover_rate
    mutation_rate = cfg.mutation_rate

    population = _mscga_generate_population(pop_size, n)

    best_path = None
    best_distance = float("inf")
    no_improve = 0
    max_no_improve = 25
    restart_count = 0
    max_restarts = 5

    gen_history = []
    cur_dist_history = []
    best_dist_history = []

    for gen in range(generations):
        if cancel_event is not None and cancel_event.is_set():
            return None
        distances = [_mscga_path_total(p, dist_matrix, closed_tour) for p in population]
        fitness_list = [1.0 / d if d > 0 else 0.0 for d in distances]

        cur_best_idx = distances.index(min(distances))
        cur_distance = distances[cur_best_idx]
        if cur_distance < best_distance:
            best_distance = cur_distance
            best_path = population[cur_best_idx][:]
            no_improve = 0
            if cfg.show_progress:
                print("MSCGA gen {}: best = {:.2f}".format(gen, best_distance))
        else:
            no_improve += 1

        new_pop = [best_path[:]]

        for _ in range(pop_size - 1):
            if cancel_event is not None and cancel_event.is_set():
                return None
            # Tournament selection
            t_idx = random.sample(range(pop_size), min(3, pop_size))
            t_fit = [fitness_list[i] for i in t_idx]
            parent = population[t_idx[t_fit.index(max(t_fit))]]

            if random.random() < crossover_rate:
                other = population[random.randint(0, pop_size - 1)]
                phase = gen / generations
                if phase < 1.0 / 3:
                    child = _mscga_pmx_crossover(parent, other)
                elif phase < 2.0 / 3:
                    child = _mscga_ordered_crossover(parent, other)
                else:
                    child = _mscga_cycle_crossover(parent, other)
            else:
                child = parent[:]

            # Mutation + local search (phase-dependent)
            phase = gen / generations
            if phase < 1.0 / 3:
                child = _mscga_scmutation(child, mutation_rate * 2.0)
                child = _mscga_inversion_mutation(child, mutation_rate * 1.8)
                if random.random() < cfg.two_opt_early:
                    child = _mscga_two_opt(child, dist_matrix, cancel_event)
            elif phase < 2.0 / 3:
                child = _mscga_inversion_mutation(child, mutation_rate)
                child = _mscga_swap_mutation(child, mutation_rate)
                child = _mscga_insertion_mutation(child, mutation_rate * 0.8)
                if random.random() < cfg.two_opt_mid:
                    child = _mscga_two_opt(child, dist_matrix, cancel_event)
            else:
                child = _mscga_adaptive_mutation(child, mutation_rate * 0.5, gen, generations)
                child = _mscga_insertion_mutation(child, mutation_rate * 0.3)
                if random.random() < cfg.two_opt_late:
                    child = _mscga_two_opt(child, dist_matrix, cancel_event)

            new_pop.append(child)

        population = new_pop

        # Population restart when stuck
        if no_improve > max_no_improve and restart_count < max_restarts:
            restart_count += 1
            elite_size = min(pop_size, max(pop_size // 2, 10))
            elite = sorted(population, key=lambda x: _mscga_path_total(x, dist_matrix, closed_tour))[:elite_size]
            population = elite + _mscga_generate_population(pop_size - elite_size, n)
            no_improve = 0
            mutation_rate *= 1.2
            if cfg.show_progress:
                print("MSCGA restart #{}, mutation_rate={:.3f}".format(restart_count, mutation_rate))

        gen_history.append(gen)
        cur_dist_history.append(cur_distance)
        best_dist_history.append(best_distance)

        if no_improve > max_no_improve * 2:
            if cfg.show_progress:
                print("MSCGA early stop at gen {}".format(gen))
            break

    # Final 2-opt polish
    best_path = _mscga_two_opt(best_path, dist_matrix, cancel_event=cancel_event)
    if cancel_event is not None and cancel_event.is_set():
        return None
    best_distance = _mscga_path_total(best_path, dist_matrix, closed_tour)

    return {
        "best_tour": np.array(best_path),
        "best_length": best_distance,
        "history": {
            "generations": gen_history,
            "current_distance": cur_dist_history,
            "best_distance": best_dist_history,
        },
    }
