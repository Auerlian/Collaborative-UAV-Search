"""Furniture and props, and the rules for placing them in each room type.

Furniture is from Gazebo Fuel (app.gazebosim.org), included by link. Props are from Fuel too, or from
Poly Haven (polyhaven.com) and stored under models/props/. Sizes were measured from each model's meshes.
Licences are listed in models/props/CREDITS.md; CC-BY models need crediting in the project report.
"""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Model:
    """A Fuel model and its bounding box in the model's own frame.

    size is the (x, y, z) extent. centre is the (x, y) centre of the bounding box, since model origins are
    not always in the middle. back is the side ('+x', '-x', '+y' or '-y') that goes against a wall, or the
    side facing away from what it is placed in front of; None if the model looks the same from every side.
    base is how far the lowest point of the mesh is above the model's origin, and top is the height of the
    surface other items can stand on (None if nothing goes on it).
    A Fuel model has an owner and version. A local model has a path to its mesh, relative to the project
    folder, plus the roll and scale it needs in Gazebo; size, centre and base are after those.
    """
    name: str
    version: int
    size: tuple
    centre: tuple
    back: str
    base: float = 0.0
    top: float = None
    owner: str = 'OpenRobotics'
    path: str = None
    roll: float = 0.0
    scale: float = 1.0

    @property
    def uri(self):
        # Gazebo resolves this pinned form itself; a browser shows 404 for it. Spaces stay literal.
        return f'https://fuel.gazebosim.org/1.0/{self.owner}/models/{self.name}/{self.version}'


def poly_haven(name, size, centre, back, base=0.0, top=None, scale=1.0):
    """A Poly Haven model stored under models/props/. glTF is Y-up, so it is rolled 90 degrees to stand up."""
    return Model(name, 0, size, centre, back, base, top, None, f'models/props/{name}/{name}.gltf', math.pi / 2, scale)


BED = Model('Bed', 1, (2.26, 2.47, 0.77), (0.16, -0.05), '+y')
SINGLE_BED = Model('NormalBed', 2, (2.02, 1.04, 0.64), (0.01, 0.0), '-x')
BEDSIDE_TABLE = Model('BedsideTable', 2, (0.58, 0.50, 0.89), (0.01, 0.0), '-x', top=0.89)
DRAWER = Model('Drawer', 2, (0.41, 0.50, 0.62), (0.0, -0.01), '+y', top=0.63)
TOILET = Model('Toilet', 2, (0.72, 0.58, 0.83), (-0.07, 0.0), '-x')
BATHTUB = Model('Bathtub', 1, (1.86, 0.89, 0.71), (0.0, 0.02), '+y')
REFRIGERATOR = Model('Refrigerator', 1, (0.79, 0.72, 1.73), (0.03, 0.0), '-x')
OVEN = Model('Oven', 1, (0.75, 0.96, 1.06), (0.0, 0.0), '-x')
KITCHEN_COUNTERTOP = Model('KitchenCountertop', 3, (0.74, 2.29, 1.01), (0.01, 0.0), '-x', top=0.76)
KITCHEN_SINK = Model('KitchenSink', 2, (0.79, 0.76, 0.92), (0.04, 0.0), '-x')
TABLE = Model('Table', 4, (1.50, 0.80, 1.01), (0.0, 0.0), None, top=1.015)  # CC0
DINING_CHAIR = Model('Dining Chair', 1, (0.43, 0.54, 0.96), (-0.01, 0.03), '+y')
CABINET = Model('Cabinet', 3, (0.47, 0.49, 1.02), (0.01, 0.0), '-y', top=1.02)  # CC0
SOFA = Model('Sofa', 3, (1.04, 1.80, 0.94), (0.02, 0.0), '-x')
ARMCHAIR = Model('Armchair', 2, (0.70, 0.70, 0.67), (0.0, 0.03), '+y')
COFFEE_TABLE = Model('CoffeeTable', 2, (0.73, 0.73, 0.37), (0.0, 0.0), None, top=0.37)
TV_STAND = Model('TVStand', 2, (1.60, 0.44, 0.45), (0.0, -0.01), '+y', top=0.45)
BOOKSHELF = Model('Bookshelf', 4, (0.92, 0.40, 1.20), (0.0, -0.20), '+y', top=1.2)  # CC0
SQUARE_SHELF = Model('SquareShelf', 3, (0.77, 0.39, 0.77), (0.0, 0.0), '+y')

# Props from Fuel.
FLOOR_LAMP = Model('LampAndStand', 3, (0.62, 0.53, 1.02), (0.0, 0.0), None)
BACKPACK = Model('Backpack', 3, (0.44, 0.26, 0.52), (0.0, -0.01), None)  # CC0
TRASH_BIN = Model('TrashBin', 2, (0.27, 0.38, 0.45), (0.0, 0.0), None)
TOASTER = Model('Black_and_Decker_TR3500SD_2Slice_Toaster', 1, (0.17, 0.30, 0.19), (0.0, 0.0), None,
                owner='GoogleResearch')
TEDDY = Model('Lovable_Huggable_Cuddly_Boutique_Teddy_Bear_Beige', 1, (0.27, 0.37, 0.12), (0.0, -0.01), None,
              owner='GoogleResearch')
PLATE = Model('Threshold_Dinner_Plate_Square_Rim_White_Porcelain', 1, (0.27, 0.27, 0.04), (0.0, 0.0), None,
              owner='GoogleResearch')

# Props from Poly Haven (CC0). Wall decorations have their back on +y and their origin at their middle.
PLANT = poly_haven('potted_plant_02', (0.70, 0.66, 0.84), (-0.05, 0.09), None)
SMALL_PLANT = poly_haven('potted_plant_04', (0.17, 0.19, 0.27), (0.0, -0.01), None)
CEILING_LAMP = poly_haven('modern_ceiling_lamp_01', (0.43, 0.43, 0.95), (0.0, 0.0), None, base=0.221)
CHANDELIER = poly_haven('Chandelier_01', (0.75, 0.82, 0.80), (0.0, -0.01), None, base=-0.798)
PICTURE = poly_haven('hanging_picture_frame_01', (0.59, 0.02, 0.84), (0.0, -0.01), '+y', base=-0.421)
WIDE_PICTURE = poly_haven('hanging_picture_frame_02', (0.75, 0.03, 0.50), (0.0, -0.02), '+y', base=-0.279)
WALL_CLOCK = poly_haven('wall_clock', (0.32, 0.05, 0.32), (0.0, -0.02), '+y', base=-0.16)
MIRROR = poly_haven('ornate_mirror_01', (0.49, 0.03, 0.74), (0.0, -0.01), '+y', base=-0.411)
TV = poly_haven('Television_01', (0.60, 0.47, 0.46), (0.0, 0.02), '+y')
GUITAR = poly_haven('Ukulele_01', (0.34, 0.10, 1.00), (0.0, -0.01), '+y', scale=1.9)  # a ukulele, scaled up
KETTLE = poly_haven('vintage_electric_kettle', (0.32, 0.25, 0.31), (-0.01, 0.0), None)
FRUIT_BOWL = poly_haven('wooden_bowl_01', (0.31, 0.31, 0.09), (0.0, 0.0), None)
VASE = poly_haven('ceramic_vase_01', (0.20, 0.20, 0.40), (0.0, 0.0), None)
ALARM_CLOCK = poly_haven('alarm_clock_01', (0.13, 0.07, 0.17), (0.0, -0.01), '+y')
BASKET = poly_haven('wicker_basket_02', (0.35, 0.25, 0.20), (0.07, 0.02), None)
CARDBOARD_BOX = poly_haven('cardboard_box_01', (0.39, 0.52, 0.34), (0.0, -0.03), None, base=-0.007)
CLEANER = poly_haven('all_purpose_cleaner', (0.16, 0.12, 0.32), (0.0, 0.0), None)
SIDE_TABLE = poly_haven('side_table_01', (0.55, 0.45, 0.55), (0.0, 0.0), None, top=0.55)


@dataclass(frozen=True)
class Item:
    """One line of a room's furniture list.

    placement is one of:
      'wall'       on the floor, back against a wall
      'centre'     on the open floor, away from the walls
      'front_of'   on the floor in front of the parent model, facing it (any side if the parent has no back)
      'on'         standing on the top surface of the parent model
      'wall_hung'  flat on a wall, its middle at a random height in heights
      'ceiling'    hanging from the ceiling near the middle of the room
    A room includes the item with probability chance, and then places a random count between
    min_count and max_count. alternatives are tried, in order, when model does not fit.
    Required items are always included; if one cannot be placed, the room's type is changed.
    """
    model: Model
    placement: str
    min_count: int = 1
    max_count: int = 1
    chance: float = 1.0
    required: bool = False
    parent: Model = None
    alternatives: tuple = ()
    heights: tuple = None


# The original furniture. Everything else in the catalogue is a prop, left out at lower detail levels.
FURNITURE = (BED, SINGLE_BED, BEDSIDE_TABLE, DRAWER, TOILET, BATHTUB, REFRIGERATOR, OVEN, KITCHEN_COUNTERTOP, KITCHEN_SINK,
             TABLE, DINING_CHAIR, CABINET, SOFA, ARMCHAIR, COFFEE_TABLE, TV_STAND, BOOKSHELF, SQUARE_SHELF)

PICTURE_HEIGHTS = (1.4, 1.65)
CLOCK_HEIGHTS = (1.75, 1.95)

# Required items come first so they get the pick of the walls, and items go after anything they stand on.
CATALOGUE = {
    'bedroom': [
        Item(BED, 'wall', required=True, alternatives=(SINGLE_BED,)),
        Item(BEDSIDE_TABLE, 'wall', 1, 2, chance=0.9),
        Item(DRAWER, 'wall', chance=0.6),
        Item(ALARM_CLOCK, 'on', parent=BEDSIDE_TABLE, chance=0.5),
        Item(SMALL_PLANT, 'on', parent=BEDSIDE_TABLE, chance=0.3),
        Item(TEDDY, 'on', parent=DRAWER, chance=0.3),
        Item(FLOOR_LAMP, 'wall', chance=0.3),
        Item(GUITAR, 'wall', chance=0.3),
        Item(BACKPACK, 'wall', chance=0.4),
        Item(BASKET, 'wall', chance=0.3),
        Item(PLANT, 'wall', chance=0.3),
        Item(MIRROR, 'wall_hung', chance=0.4, heights=PICTURE_HEIGHTS),
        Item(CEILING_LAMP, 'ceiling', chance=0.9),
    ],
    'bathroom': [
        Item(TOILET, 'wall', required=True),
        Item(BATHTUB, 'wall', chance=0.8),
        Item(CLEANER, 'wall', chance=0.4),
        Item(BASKET, 'wall', chance=0.3),
        Item(MIRROR, 'wall_hung', chance=0.7, heights=PICTURE_HEIGHTS),
        Item(CEILING_LAMP, 'ceiling', chance=0.8),
    ],
    'kitchen': [
        Item(OVEN, 'wall', required=True),
        Item(REFRIGERATOR, 'wall', required=True),
        Item(KITCHEN_COUNTERTOP, 'wall', chance=0.9),  # before the sink: it needs the longest free wall
        Item(KITCHEN_SINK, 'wall', chance=0.9),
        Item(KETTLE, 'on', parent=KITCHEN_COUNTERTOP, chance=0.7),
        Item(TOASTER, 'on', parent=KITCHEN_COUNTERTOP, chance=0.5),
        Item(FRUIT_BOWL, 'on', parent=KITCHEN_COUNTERTOP, chance=0.5),
        Item(TRASH_BIN, 'wall', chance=0.7),
        Item(WALL_CLOCK, 'wall_hung', chance=0.4, heights=CLOCK_HEIGHTS),
        Item(CEILING_LAMP, 'ceiling', chance=0.9),
    ],
    'dining_room': [
        Item(TABLE, 'centre', required=True),
        Item(DINING_CHAIR, 'front_of', 2, 6, parent=TABLE),
        Item(CABINET, 'wall', chance=0.5),
        Item(PLATE, 'on', 2, 4, parent=TABLE, chance=0.7),
        Item(VASE, 'on', parent=TABLE, chance=0.5),
        Item(SMALL_PLANT, 'on', parent=CABINET, chance=0.4),
        Item(PLANT, 'wall', chance=0.4),
        Item(WIDE_PICTURE, 'wall_hung', chance=0.6, heights=PICTURE_HEIGHTS),
        Item(CHANDELIER, 'ceiling', chance=0.9, alternatives=(CEILING_LAMP,)),
    ],
    'living_room': [
        Item(SOFA, 'wall', required=True),
        Item(COFFEE_TABLE, 'front_of', parent=SOFA, chance=0.8),
        Item(ARMCHAIR, 'wall', 1, 2, chance=0.7),
        Item(TV_STAND, 'wall', chance=0.6),
        Item(BOOKSHELF, 'wall', chance=0.5),
        Item(TV, 'on', parent=TV_STAND, chance=0.9),
        Item(VASE, 'on', parent=COFFEE_TABLE, chance=0.4),
        Item(SMALL_PLANT, 'on', parent=BOOKSHELF, chance=0.4),
        Item(PLANT, 'wall', chance=0.6),
        Item(FLOOR_LAMP, 'wall', chance=0.5),
        Item(SIDE_TABLE, 'wall', chance=0.4),
        Item(PICTURE, 'wall_hung', chance=0.5, heights=PICTURE_HEIGHTS),
        Item(WIDE_PICTURE, 'wall_hung', chance=0.5, heights=PICTURE_HEIGHTS),
        Item(WALL_CLOCK, 'wall_hung', chance=0.3, heights=CLOCK_HEIGHTS),
        Item(CEILING_LAMP, 'ceiling', chance=0.9),
    ],
    'cupboard': [
        Item(SQUARE_SHELF, 'wall', 1, 3, required=True),
        Item(BOOKSHELF, 'wall', chance=0.5),
        Item(CARDBOARD_BOX, 'wall', 1, 2, chance=0.7),
        Item(CLEANER, 'wall', chance=0.5),
    ],
    'corridor': [  # floor kept clear for flying; only things on the walls and ceiling
        Item(PICTURE, 'wall_hung', chance=0.5, heights=PICTURE_HEIGHTS),
        Item(WIDE_PICTURE, 'wall_hung', chance=0.4, heights=PICTURE_HEIGHTS),
        Item(MIRROR, 'wall_hung', chance=0.3, heights=PICTURE_HEIGHTS),
        Item(WALL_CLOCK, 'wall_hung', chance=0.3, heights=CLOCK_HEIGHTS),
        Item(CEILING_LAMP, 'ceiling', chance=0.9),
    ],
}
