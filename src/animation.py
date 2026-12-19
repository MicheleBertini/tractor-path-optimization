import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.patches import Rectangle
from matplotlib.transforms import Affine2D
from shapely.geometry import box, GeometryCollection
from src.state import OperatingMode


# PATH PREPARATION
def prepare_path(field, tractor, path, headland):
    points = np.array([[state.x, state.y] for state in path])
    lengths = np.linalg.norm(np.diff(points, axis=0), axis=1)
    mask = np.r_[lengths > 1e-8, True]
    points = points[mask]
    states = [state for state, keep in zip(path, mask) if keep]
    delta = np.diff(points, axis=0)
    lengths = np.linalg.norm(delta, axis=1)
    cumulative = np.r_[0.0, np.cumsum(lengths)]
    active = np.array([state.plow_active for state in states[:-1]])
    fuel = np.array(
        [
            tractor.fuel_consumption(distance, state.mode)
            for distance, state in zip(lengths, states[:-1])
        ]
    )
    cumulative_fuel = np.r_[0.0, np.cumsum(fuel)]
    times = np.array(
        [distance / abs(state.speed) for distance, state in zip(lengths, states[:-1])]
    )
    cumulative_time = np.r_[0.0, np.cumsum(times)]
    direction = np.sign(delta[:, 1]) * active
    cuts = np.r_[0, np.flatnonzero(np.diff(direction)) + 1, len(delta)]
    strips = []
    covered = GeometryCollection()
    half_width = tractor.working_width / 2
    for i, j in zip(cuts[:-1], cuts[1:]):
        if not active[i]:
            continue
        x, y = points[i]
        end = points[j, 1]
        left = max(0.0, x - half_width)
        right = min(field.width, x + half_width)
        strip = box(left, min(y, end), right, max(y, end))
        strips.append((cumulative[i], cumulative[j], left, right, y, end, covered))
        covered = covered.union(strip)
    # UNCOVERED AREA ANALYSIS
    return (
        points,
        cumulative,
        active,
        cumulative_fuel,
        cumulative_time,
        strips,
        states,
    )


# TRACTOR ANIMATION
def animate_tractor(field, tractor, path, headland=13, export=None):
    points, cumulative, active, cumulative_fuel, cumulative_time, strips, states = (
        prepare_path(field, tractor, path, headland)
    )
    fig, ax = plt.subplots(figsize=(12, 9))
    fig.subplots_adjust(left=0.06, right=0.74, bottom=0.08, top=0.93)
    fig.patch.set_facecolor("#F6F5EE")
    ax.set_aspect("equal")
    ax.set_xlim(-4, field.width + 4)
    from src.forward_exit import exit_start, exit_boundary

    gate = exit_boundary(field, tractor)
    first_exit = exit_start(field, tractor, states)
    ax.set_ylim(-tractor.length - 2, field.height + 4)
    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    ax.set_title("Tractor Path Simulation", fontsize=16, fontweight="bold")
    # FIELD
    field_patch = Rectangle(
        (0, 0),
        field.width,
        field.height,
        facecolor="#EFD28B",
        edgecolor="#74552E",
        linewidth=2,
    )
    ax.add_patch(field_patch)
    # PLOWED SURFACE
    patches = []
    for _, _, left, right, y, _, _ in strips:
        patch = Rectangle(
            (left, y), right - left, 0, facecolor="#966040", edgecolor="none"
        )
        ax.add_patch(patch)
        patches.append(patch)
    # HEADLANDS
    for y in (headland, field.height - headland):
        ax.hlines(y, 0, field.width, color="#87622C", linewidth=0.8, linestyle=":")
    # PLANNED PATH
    ax.plot(
        points[:, 0],
        points[:, 1],
        linestyle="--",
        color="#625841",
        linewidth=0.9,
        alpha=0.6,
    )
    (trail,) = ax.plot([], [], color="#F7F4DF", linewidth=1.2)
    ax.scatter(*field.entrance, color="blue", s=40, zorder=4)
    # TRACTOR GEOMETRY
    L = tractor.length
    W = tractor.width
    B = tractor.working_width
    parts = []

    def add_part(x, y, width, height, color):
        item = Rectangle(
            (x, y),
            width,
            height,
            facecolor=color,
            edgecolor="#182D28",
            linewidth=0.45,
            zorder=6,
        )
        ax.add_patch(item)
        parts.append(item)
        return item

    body = add_part(0, -0.34 * W, L, 0.68 * W, "#279553")
    for y in (-0.5 * W, 0.3 * W):
        add_part(0, y, 0.38 * L, 0.2 * W, "#202722")
        add_part(0.72 * L, y, 0.24 * L, 0.2 * W, "#202722")
    add_part(0.13 * L, -0.27 * W, 0.34 * L, 0.54 * W, "#C2E6E5")
    plow = add_part(-0.18, -B / 2, 0.36, B, "#BC3921")
    # INFORMATION PANEL
    fig.text(0.76, 0.87, "SIMULATION", fontsize=15, fontweight="bold", color="#175541")
    info = fig.text(
        0.76, 0.82, "", verticalalignment="top", fontsize=10, linespacing=1.15
    )
    fig.text(
        0.76,
        0.04,
        (
            f"FIELD   /   1 ha\nHeadland   {headland:g} m\nForward exit"
            if export
            else "CONTROLS\n\n"
            "Space     Pause / Resume\n"
            "+ / -         Speed\n"
            "R              Restart"
        ),
        fontsize=10,
        linespacing=1.3,
        verticalalignment="bottom",
    )
    state = {"distance": 0.0, "speed": 1.0, "paused": False}

    # DRAW FUNCTION
    def draw(distance):
        i = min(
            np.searchsorted(cumulative, distance, side="right") - 1, len(cumulative) - 2
        )
        fraction = (distance - cumulative[i]) / (cumulative[i + 1] - cumulative[i])
        dx, dy = points[i + 1] - points[i]
        x, y = points[i] + fraction * np.array([dx, dy])
        angle = states[i].angle
        current_mode = states[i].mode
        transform = Affine2D().rotate(angle).translate(x, y) + ax.transData
        for part in parts:
            part.set_transform(transform)
        # BOUNDARY CHECK
        tractor_shape = tractor.get_geometry(x, y, angle)
        inside = (gate if i >= first_exit else field.geometry).covers(tractor_shape)
        if not inside:
            body.set_facecolor("red")
        elif current_mode == OperatingMode.REVERSING:
            body.set_facecolor("orange")
        elif current_mode == OperatingMode.TURNING:
            body.set_facecolor("royalblue")
        else:
            body.set_facecolor("#279553")
        if active[i]:
            plow.set_facecolor("red")
        else:
            plow.set_facecolor("gray")
        trail.set_data(np.r_[points[: i + 1, 0], x], np.r_[points[: i + 1, 1], y])
        # PLOWED AREA CALCULATION
        area = 0.0
        for patch, strip in zip(patches, strips):
            a, b, left, right, start, end, prior = strip
            progress = min(1.0, max(0.0, (distance - a) / (b - a)))
            height = (end - start) * progress
            patch.set_height(height)
            if height != 0:
                segment = box(
                    left, min(start, start + height), right, max(start, start + height)
                )
                area = prior.area + segment.difference(prior).area
        # FUEL CALCULATION
        fuel = np.interp(distance, cumulative, cumulative_fuel)
        # TIME CALCULATION
        elapsed_time = np.interp(distance, cumulative, cumulative_time)
        # SIMULATION STATUS
        mode = current_mode.value
        if distance >= cumulative[-1]:
            mode = "Completed"
        elif state["paused"]:
            mode = "Paused"
        if not inside:
            mode = "Outside field"
        path_progress = 100 * distance / cumulative[-1]
        area_progress = 100 * area / field.area()
        real_speed = states[i].speed * 3.6
        if distance >= cumulative[-1] or state["paused"]:
            real_speed = 0.0
        # INFORMATION PANEL
        info.set_text(
            f"Status: {mode}\n\n"
            f"Headland: {headland:g} m\n"
            f"Speed: {real_speed:.2f} km/h\n\n"
            f"Distance\n"
            f"{distance:.1f} m\n\n"
            f"Path progress\n"
            f"{path_progress:.2f}%\n\n"
            f"Plowed area\n"
            f"{area:.1f} m²\n\n"
            f"Field coverage\n"
            f"{area_progress:.2f}%\n\n"
            f"Fuel consumption\n"
            f"{fuel:.3f} L\n\n"
            f"Elapsed time\n"
            f"{elapsed_time / 60:.2f} min"
        )
        return area, fuel

    # FRAME UPDATE
    if export:
        from PIL import Image
        from src.visualization import save_map

        export.mkdir(exist_ok=True, parents=True)
        save_map(field, path, headland, export / "optimized_path.png")
        fig.set_dpi(72)
        frames = []
        for elapsed in np.linspace(0, cumulative_time[-1], 241):
            draw(np.interp(elapsed, cumulative_time, cumulative))
            fig.canvas.draw()
            image = Image.fromarray(np.asarray(fig.canvas.buffer_rgba())).convert("RGB")
            frames.append(image.quantize(128, method=Image.Quantize.FASTOCTREE))
        frames[0].save(
            export / "simulation.gif",
            save_all=True,
            append_images=frames[1:],
            duration=[80] * 240 + [2000],
            loop=0,
        )
        plt.close(fig)
        return

    def tick(frame):
        if state["paused"]:
            return
        if state["distance"] >= cumulative[-1]:
            return
        current_time = np.interp(state["distance"], cumulative, cumulative_time)
        new_time = min(cumulative_time[-1], current_time + state["speed"])
        state["distance"] = np.interp(new_time, cumulative_time, cumulative)
        draw(state["distance"])
        if state["distance"] >= cumulative[-1]:
            anim.event_source.stop()

    # KEYBOARD CONTROLS
    def key(event):
        k = event.key
        if k in (" ", "space"):
            state["paused"] = not state["paused"]
        elif k in ("+", "="):
            state["speed"] = min(8.0, state["speed"] * 2)
        elif k == "-":
            state["speed"] = max(0.125, state["speed"] / 2)
        elif k in ("r", "R"):
            state["distance"] = 0.0
            state["paused"] = False
        else:
            return
        draw(state["distance"])
        fig.canvas.draw_idle()
        if state["paused"]:
            anim.event_source.stop()
        elif state["distance"] < cumulative[-1]:
            anim.event_source.start()

    fig.canvas.mpl_connect("key_press_event", key)
    # ANIMATION
    draw(0.0)
    anim = FuncAnimation(
        fig,
        tick,
        init_func=lambda: draw(0.0),
        interval=30,
        cache_frame_data=False,
        blit=False,
    )
    fig._tractor_animation = anim
    plt.show()
    return anim
