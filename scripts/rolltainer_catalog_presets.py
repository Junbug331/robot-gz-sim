#!/usr/bin/env python3
"""Parametric catalog rolltainer preset definitions (6 hand-over + 3 out-of-scope kinds).

Zero external dependencies (Python stdlib only). Every preset records its catalog row ID and
verified manufacturer URL; estimated and assumed dimensions carry explicit ranges in
models/lifter_amr/SPEC.md.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

VALID_BASE_STYLES = ("open_frame", "plate", "mesh", "aframe_mesh")
VALID_SIDES_STYLES = ("none", "2_ends", "3_sided", "4_sided", "4_door", "posts_shelves")


def _require_pos(name: str, val: float) -> None:
    if not isinstance(val, (int, float)) or isinstance(val, bool) or not math.isfinite(float(val)) or float(val) <= 0.0:
        raise ValueError(f"{name}={val!r} must be finite and > 0")


def _require_nonneg(name: str, val: float) -> None:
    if not isinstance(val, (int, float)) or isinstance(val, bool) or not math.isfinite(float(val)) or float(val) < 0.0:
        raise ValueError(f"{name}={val!r} must be finite and >= 0")


@dataclass(frozen=True)
class CasterSpec:
    """Single rolltainer caster (swivel=False omits the swivel joint and enforces trail_m == 0)."""

    x_m: float
    y_m: float
    wheel_diam_m: float
    wheel_width_m: float
    trail_m: float
    swivel: bool

    def __post_init__(self) -> None:
        if not math.isfinite(float(self.x_m)) or not math.isfinite(float(self.y_m)):
            raise ValueError(f"caster position ({self.x_m!r}, {self.y_m!r}) must be finite")
        _require_pos("wheel_diam_m", self.wheel_diam_m)
        _require_pos("wheel_width_m", self.wheel_width_m)
        _require_nonneg("trail_m", self.trail_m)
        if not isinstance(self.swivel, bool):
            raise ValueError(f"swivel={self.swivel!r} must be bool")
        if (not self.swivel) and self.trail_m > 1e-9:
            raise ValueError(f"fixed caster cannot have non-zero trail_m={self.trail_m}")


def _rect_casters(
    length_m: float,
    width_m: float,
    wheel_diam_m: float,
    wheel_width_m: float,
    trail_m: float,
    swivel_flags: tuple[bool, bool, bool, bool],
) -> tuple[CasterSpec, ...]:
    """Build 4 rectangular corner casters ordered (-,-), (-,+), (+,-), (+,+)."""
    hl, hw = length_m * 0.5, width_m * 0.5
    signs = ((-1.0, -1.0), (-1.0, 1.0), (1.0, -1.0), (1.0, 1.0))
    return tuple(
        CasterSpec(
            x_m=sx * hl,
            y_m=sy * hw,
            wheel_diam_m=wheel_diam_m,
            wheel_width_m=wheel_width_m,
            trail_m=trail_m if is_sw else 0.0,
            swivel=is_sw,
        )
        for (sx, sy), is_sw in zip(signs, swivel_flags)
    )


def _trapezoid_casters(
    length_m: float,
    front_width_m: float,
    rear_width_m: float,
    wheel_diam_m: float,
    wheel_width_m: float,
    trail_m: float,
    swivel_flags: tuple[bool, bool, bool, bool],
) -> tuple[CasterSpec, ...]:
    """Build 4 A-frame trapezoidal casters: -X end at front_width_m, +X end tapered to rear_width_m."""
    hl = length_m * 0.5
    hf, hr = front_width_m * 0.5, rear_width_m * 0.5
    coords = ((-hl, -hf), (-hl, hf), (hl, -hr), (hl, hr))
    return tuple(
        CasterSpec(
            x_m=x,
            y_m=y,
            wheel_diam_m=wheel_diam_m,
            wheel_width_m=wheel_width_m,
            trail_m=trail_m if is_sw else 0.0,
            swivel=is_sw,
        )
        for (x, y), is_sw in zip(coords, swivel_flags)
    )


@dataclass(frozen=True)
class CatalogRolltainerSpec:
    """Parametric physical and visual specification of a real-world or out-of-scope rolltainer."""

    name: str
    catalog_id: str
    description: str
    source_url: str
    outer_len_m: float
    outer_wid_m: float
    wheel_rect_len_m: float
    wheel_rect_wid_m: float
    underside_z_m: float
    base_thick_m: float
    top_z_m: float
    base_style: str
    sides_style: str
    casters: tuple[CasterSpec, ...]
    total_mass_kg: float
    enterable: bool
    out_of_scope: bool
    base_rgba: tuple[float, float, float, float]
    cage_rgba: tuple[float, float, float, float]
    wheel_rgba: tuple[float, float, float, float]
    shelf_count: int = 0
    aframe_rear_wid_m: float | None = None

    def __post_init__(self) -> None:
        for fname in (
            "outer_len_m", "outer_wid_m", "wheel_rect_len_m", "wheel_rect_wid_m",
            "underside_z_m", "base_thick_m", "top_z_m", "total_mass_kg",
        ):
            _require_pos(fname, getattr(self, fname))
        if self.top_z_m + 1e-6 < self.underside_z_m + self.base_thick_m:
            raise ValueError(
                f"{self.name}: top_z_m={self.top_z_m} must be >= underside_z_m + base_thick_m"
            )
        if self.base_style not in VALID_BASE_STYLES:
            raise ValueError(f"{self.name}: unknown base_style '{self.base_style}'")
        if self.sides_style not in VALID_SIDES_STYLES:
            raise ValueError(f"{self.name}: unknown sides_style '{self.sides_style}'")
        if not self.casters:
            raise ValueError(f"{self.name}: casters must be non-empty")
        for idx, c in enumerate(self.casters):
            if self.underside_z_m < c.wheel_diam_m + 0.012 - 1e-9:
                raise ValueError(
                    f"{self.name}: underside_z_m={self.underside_z_m} too low for caster {idx} "
                    f"wheel_diam_m={c.wheel_diam_m}"
                )
        if self.aframe_rear_wid_m is not None:
            _require_pos("aframe_rear_wid_m", self.aframe_rear_wid_m)

    @property
    def primary_wheel_diam_m(self) -> float:
        return self.casters[0].wheel_diam_m

    @property
    def primary_wheel_width_m(self) -> float:
        return self.casters[0].wheel_width_m

    @property
    def primary_trail_m(self) -> float:
        for c in self.casters:
            if c.swivel:
                return c.trail_m
        return 0.0

    @property
    def entry_side(self) -> str:
        return "long" if self.enterable else "none"


# Six new catalog hand-over rows (real_rack lives untouched in rig_params.py / rolltainer_real_rack_sdf.py)
# plus three out-of-scope refusal kinds (A-frame trapezoid, 6-wheel U-boat, low HDPE dolly).
CATALOG_PRESETS: dict[str, CatalogRolltainerSpec] = {
    "long_kt4_1706x806": CatalogRolltainerSpec(
        name="long_kt4_1706x806",
        catalog_id="rt_wanzl_kt4_1706",
        description="Class 4 Wanzl KT4 commissioning rolltainer (1.706 x 0.806 m, 160 mm 2F+2S, 3-sided wire)",
        source_url="https://www.wanzl.com/en_GB/products/trolleys/order-picking-trolleys/kt4-order-picking-trolley~p1525",
        outer_len_m=1.706,
        outer_wid_m=0.806,
        wheel_rect_len_m=1.546,
        wheel_rect_wid_m=0.646,
        underside_z_m=0.195,
        base_thick_m=0.040,
        top_z_m=1.850,
        base_style="plate",
        sides_style="3_sided",
        casters=_rect_casters(1.546, 0.646, 0.160, 0.045, 0.055, (False, False, True, True)),
        total_mass_kg=70.0,
        enterable=True,
        out_of_scope=False,
        base_rgba=(0.64, 0.50, 0.34, 1.0),
        cage_rgba=(0.74, 0.77, 0.80, 1.0),
        wheel_rgba=(0.20, 0.24, 0.30, 1.0),
    ),
    "danish_cc_1350x560": CatalogRolltainerSpec(
        name="danish_cc_1350x560",
        catalog_id="rt_kruizinga_danish",
        description="Class 4 Kruizinga Danish rolltainer / CC container (1.350 x 0.560 m, 125 mm 2F+2S, 4 posts + 4 shelves)",
        source_url="https://www.kruizinga.com/flower-cart-flower-cart-danish-cart-4-adjustable-shelves/1822hsb135619p_266",
        outer_len_m=1.350,
        outer_wid_m=0.560,
        wheel_rect_len_m=1.210,
        wheel_rect_wid_m=0.420,
        underside_z_m=0.170,
        base_thick_m=0.035,
        top_z_m=1.895,
        base_style="plate",
        sides_style="posts_shelves",
        shelf_count=4,
        casters=_rect_casters(1.210, 0.420, 0.125, 0.038, 0.045, (False, False, True, True)),
        total_mass_kg=37.0,
        enterable=True,
        out_of_scope=False,
        base_rgba=(0.72, 0.58, 0.40, 1.0),
        cage_rgba=(0.76, 0.78, 0.80, 1.0),
        wheel_rgba=(0.88, 0.88, 0.86, 1.0),
    ),
    "wide_euro_rotom_48279": CatalogRolltainerSpec(
        name="wide_euro_rotom_48279",
        catalog_id="rt_rotom_48279",
        description="Class 3 Rotom UK 48279 wide Euro rolltainer (1.350 x 0.950 m, 125 mm 4S, 3-sided wire)",
        source_url="https://rotom.co.uk/pdf/specification/uk/Rotom_Product_specification_48279.pdf",
        outer_len_m=1.350,
        outer_wid_m=0.950,
        wheel_rect_len_m=1.210,
        wheel_rect_wid_m=0.810,
        underside_z_m=0.165,
        base_thick_m=0.050,
        top_z_m=1.820,
        base_style="plate",
        sides_style="3_sided",
        casters=_rect_casters(1.210, 0.810, 0.125, 0.040, 0.045, (True, True, True, True)),
        total_mass_kg=68.8,
        enterable=True,
        out_of_scope=False,
        base_rgba=(0.56, 0.60, 0.64, 1.0),
        cage_rgba=(0.76, 0.78, 0.82, 1.0),
        wheel_rgba=(0.45, 0.48, 0.52, 1.0),
    ),
    "euro_dolly_km217": CatalogRolltainerSpec(
        name="euro_dolly_km217",
        catalog_id="rt_kongamek_km217",
        description="Class 3 boundary Kongamek KM217 open steel dolly (1.200 x 0.800 m, 200 x 50 mm 2F+2S, open frame)",
        source_url="https://www.kongamek.com/perfionproducts/pallvagnar/pallvagn-/?branch=",
        outer_len_m=1.200,
        outer_wid_m=0.800,
        wheel_rect_len_m=1.040,
        wheel_rect_wid_m=0.640,
        underside_z_m=0.238,
        base_thick_m=0.067,
        top_z_m=0.305,
        base_style="open_frame",
        sides_style="none",
        casters=_rect_casters(1.040, 0.640, 0.200, 0.050, 0.065, (False, False, True, True)),
        total_mass_kg=23.5,
        enterable=False,
        out_of_scope=False,
        base_rgba=(0.18, 0.44, 0.72, 1.0),
        cage_rgba=(0.18, 0.44, 0.72, 1.0),
        wheel_rgba=(0.18, 0.19, 0.21, 1.0),
    ),
    "asia_std_tht5a": CatalogRolltainerSpec(
        name="asia_std_tht5a",
        catalog_id="rt_trusco_tht5a",
        description="Class 2 TRUSCO THT-5A mid-size rolltainer (1.100 x 0.800 m, 150 mm 2F+2S, 3-sided green cage)",
        source_url="https://www.orange-book.com/ja/c/products/index.html?itemCd=THT5A+++++++++++++++++++++++++8000",
        outer_len_m=1.100,
        outer_wid_m=0.800,
        wheel_rect_len_m=0.940,
        wheel_rect_wid_m=0.640,
        underside_z_m=0.191,
        base_thick_m=0.050,
        top_z_m=1.708,
        base_style="plate",
        sides_style="3_sided",
        casters=_rect_casters(0.940, 0.640, 0.150, 0.042, 0.055, (False, False, True, True)),
        total_mass_kg=63.0,
        enterable=False,
        out_of_scope=False,
        base_rgba=(0.24, 0.50, 0.34, 1.0),
        cage_rgba=(0.26, 0.56, 0.36, 1.0),
        wheel_rgba=(0.22, 0.24, 0.26, 1.0),
    ),
    "compact_retail_hoza_820x680": CatalogRolltainerSpec(
        name="compact_retail_hoza_820x680",
        catalog_id="rt_hoza_3pl",
        description="Class 1 Hoza compact retail rolltainer (0.820 x 0.680 m, 125 mm 2F+2S, plastic base, 3-sided wire)",
        source_url="https://hoza.com/products/standard-roll-containers/roll-container-3-sided-820x680x1900mm-plastic-base,-500-kg",
        outer_len_m=0.820,
        outer_wid_m=0.680,
        wheel_rect_len_m=0.680,
        wheel_rect_wid_m=0.540,
        underside_z_m=0.160,
        base_thick_m=0.055,
        top_z_m=1.900,
        base_style="plate",
        sides_style="3_sided",
        casters=_rect_casters(0.680, 0.540, 0.125, 0.038, 0.045, (False, False, True, True)),
        total_mass_kg=33.5,
        enterable=False,
        out_of_scope=False,
        base_rgba=(0.16, 0.36, 0.64, 1.0),
        cage_rgba=(0.76, 0.78, 0.82, 1.0),
        wheel_rgba=(0.86, 0.86, 0.84, 1.0),
    ),
    "out_aframe_rotom_46260": CatalogRolltainerSpec(
        name="out_aframe_rotom_46260",
        catalog_id="rt_rotom_46260",
        description="Out-of-scope Rotom UK 46260 nestable A-frame trapezoid rolltainer (0.850 x 0.735 m, 125 mm 2F+2S, 4-sided + door)",
        source_url="https://rotom.co.uk/pdf/specification/2/Rotom_Product_specification_46260.pdf",
        outer_len_m=0.850,
        outer_wid_m=0.735,
        wheel_rect_len_m=0.710,
        wheel_rect_wid_m=0.600,
        underside_z_m=0.160,
        base_thick_m=0.040,
        top_z_m=1.690,
        base_style="aframe_mesh",
        sides_style="4_door",
        casters=_trapezoid_casters(0.710, 0.600, 0.440, 0.125, 0.038, 0.045, (False, False, True, True)),
        total_mass_kg=54.0,
        enterable=False,
        out_of_scope=True,
        base_rgba=(0.66, 0.68, 0.72, 1.0),
        cage_rgba=(0.74, 0.76, 0.80, 1.0),
        wheel_rgba=(0.90, 0.90, 0.88, 1.0),
        aframe_rear_wid_m=0.440,
    ),
    "out_six_wheel_natcart_1660": CatalogRolltainerSpec(
        name="out_six_wheel_natcart_1660",
        catalog_id="rt_natcart_1660",
        description="Out-of-scope National Cart 1660-DD 6-wheel U-boat (1.600 x 0.406 m, 2x203 mm center rigid + 4x102 mm corner swivel)",
        source_url="https://nationalcart.com/wp-content/uploads/2020/04/Heavy-Duty-U-Boats.pdf",
        outer_len_m=1.600,
        outer_wid_m=0.406,
        wheel_rect_len_m=1.440,
        wheel_rect_wid_m=0.266,
        underside_z_m=0.230,
        base_thick_m=0.045,
        top_z_m=1.549,
        base_style="plate",
        sides_style="2_ends",
        casters=(
            # Indices 0..3: 4 corner swivel casters (102 x 32 mm on dropped brackets).
            *_rect_casters(1.440, 0.266, 0.102, 0.032, 0.035, (True, True, True, True)),
            # Indices 4..5: 2 center rigid wheels (203 x 51 mm, no swivel joint).
            CasterSpec(x_m=0.0, y_m=-0.162, wheel_diam_m=0.203, wheel_width_m=0.051, trail_m=0.0, swivel=False),
            CasterSpec(x_m=0.0, y_m=0.162, wheel_diam_m=0.203, wheel_width_m=0.051, trail_m=0.0, swivel=False),
        ),
        total_mass_kg=41.7,
        enterable=False,
        out_of_scope=True,
        base_rgba=(0.14, 0.34, 0.62, 1.0),
        cage_rgba=(0.16, 0.38, 0.66, 1.0),
        wheel_rgba=(0.82, 0.38, 0.14, 1.0),
    ),
    "out_low_dolly_rotom_41562": CatalogRolltainerSpec(
        name="out_low_dolly_rotom_41562",
        catalog_id="rt_rotom_41562",
        description="Out-of-scope Rotom UK 41562 low HDPE dolly (0.610 x 0.410 x 0.150 m, 100 mm 4S, base plate crosses laser plane)",
        source_url="https://rotom.co.uk/pdf/specification/uk/Rotom_Product_specification_41562.pdf",
        outer_len_m=0.610,
        outer_wid_m=0.410,
        wheel_rect_len_m=0.470,
        wheel_rect_wid_m=0.270,
        underside_z_m=0.115,
        base_thick_m=0.035,
        top_z_m=0.150,
        base_style="plate",
        sides_style="none",
        casters=_rect_casters(0.470, 0.270, 0.100, 0.032, 0.035, (True, True, True, True)),
        total_mass_kg=6.0,
        enterable=False,
        out_of_scope=True,
        base_rgba=(0.12, 0.42, 0.78, 1.0),
        cage_rgba=(0.12, 0.42, 0.78, 1.0),
        wheel_rgba=(0.35, 0.38, 0.42, 1.0),
    ),
}

DEFAULT_PARKED_ROW: tuple[str, ...] = ("asia_std_tht5a", "long_kt4_1706x806", "danish_cc_1350x560")
DEFAULT_PARKED_ROW_GAP_M = 0.300


def get_catalog_preset(name: str) -> CatalogRolltainerSpec:
    if name not in CATALOG_PRESETS:
        raise ValueError(f"unknown catalog preset '{name}' (available: {', '.join(sorted(CATALOG_PRESETS))})")
    return CATALOG_PRESETS[name]
