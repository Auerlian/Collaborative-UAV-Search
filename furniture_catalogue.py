"""Furniture models from Gazebo Fuel (app.gazebosim.org) and the rules for placing them in each room type.

All models are by OpenRobotics. Sizes were measured from each model's visual meshes at the pinned
version. Licences: CC-BY 4.0 unless marked CC0; CC-BY models need crediting in the project report.
"""
from dataclasses import dataclass


@dataclass(frozen=True)
class Model:
    """A Fuel model and its bounding box in the model's own frame.

    size is the (x, y, z) extent. centre is the (x, y) centre of the bounding box, since model origins are
    not always in the middle. back is the side ('+x', '-x', '+y' or '-y') that goes against a wall, or the
    side facing away from what it is placed in front of; None if the model looks the same from every side.
    """
    name: str
    version: int
    size: tuple
    centre: tuple
    back: str

    @property
    def uri(self):
        # Gazebo resolves this pinned form itself; a browser shows 404 for it. Spaces stay literal.
        return f'https://fuel.gazebosim.org/1.0/OpenRobotics/models/{self.name}/{self.version}'


BED = Model('Bed', 1, (2.26, 2.47, 0.77), (0.16, -0.05), '+y')
SINGLE_BED = Model('NormalBed', 2, (2.02, 1.04, 0.64), (0.01, 0.0), '-x')
BEDSIDE_TABLE = Model('BedsideTable', 2, (0.58, 0.50, 0.89), (0.01, 0.0), '-x')
DRAWER = Model('Drawer', 2, (0.41, 0.50, 0.62), (0.0, -0.01), '+y')
TOILET = Model('Toilet', 2, (0.72, 0.58, 0.83), (-0.07, 0.0), '-x')
BATHTUB = Model('Bathtub', 1, (1.86, 0.89, 0.71), (0.0, 0.02), '+y')
REFRIGERATOR = Model('Refrigerator', 1, (0.79, 0.72, 1.73), (0.03, 0.0), '-x')
OVEN = Model('Oven', 1, (0.75, 0.96, 1.06), (0.0, 0.0), '-x')
KITCHEN_COUNTERTOP = Model('KitchenCountertop', 3, (0.74, 2.29, 1.01), (0.01, 0.0), '-x')
KITCHEN_SINK = Model('KitchenSink', 2, (0.79, 0.76, 0.92), (0.04, 0.0), '-x')
TABLE = Model('Table', 4, (1.50, 0.80, 1.01), (0.0, 0.0), None)  # CC0
DINING_CHAIR = Model('Dining Chair', 1, (0.43, 0.54, 0.96), (-0.01, 0.03), '+y')
CABINET = Model('Cabinet', 3, (0.47, 0.49, 1.02), (0.01, 0.0), '-y')  # CC0
SOFA = Model('Sofa', 3, (1.04, 1.80, 0.94), (0.02, 0.0), '-x')
ARMCHAIR = Model('Armchair', 2, (0.70, 0.70, 0.67), (0.0, 0.03), '+y')
COFFEE_TABLE = Model('CoffeeTable', 2, (0.73, 0.73, 0.37), (0.0, 0.0), None)
TV_STAND = Model('TVStand', 2, (1.60, 0.44, 0.45), (0.0, -0.01), '+y')
BOOKSHELF = Model('Bookshelf', 4, (0.92, 0.40, 1.20), (0.0, -0.20), '+y')  # CC0
SQUARE_SHELF = Model('SquareShelf', 3, (0.77, 0.39, 0.77), (0.0, 0.0), '+y')


@dataclass(frozen=True)
class Item:
    """One line of a room's furniture list.

    placement is 'wall' (back against a wall), 'centre' (open floor, away from the walls) or
    'front_of' (in front of the parent model, facing it: on any side if the parent has no back).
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


# Required items come first so they get the pick of the walls.
CATALOGUE = {
    'bedroom': [
        Item(BED, 'wall', required=True, alternatives=(SINGLE_BED,)),
        Item(BEDSIDE_TABLE, 'wall', 1, 2, chance=0.9),
        Item(DRAWER, 'wall', chance=0.6),
    ],
    'bathroom': [
        Item(TOILET, 'wall', required=True),
        Item(BATHTUB, 'wall', chance=0.8),
    ],
    'kitchen': [
        Item(OVEN, 'wall', required=True),
        Item(REFRIGERATOR, 'wall', required=True),
        Item(KITCHEN_COUNTERTOP, 'wall', chance=0.9),  # before the sink: it needs the longest free wall
        Item(KITCHEN_SINK, 'wall', chance=0.9),
    ],
    'dining_room': [
        Item(TABLE, 'centre', required=True),
        Item(DINING_CHAIR, 'front_of', 2, 6, parent=TABLE),
        Item(CABINET, 'wall', chance=0.5),
    ],
    'living_room': [
        Item(SOFA, 'wall', required=True),
        Item(COFFEE_TABLE, 'front_of', parent=SOFA, chance=0.8),
        Item(ARMCHAIR, 'wall', 1, 2, chance=0.7),
        Item(TV_STAND, 'wall', chance=0.6),
        Item(BOOKSHELF, 'wall', chance=0.5),
    ],
    'cupboard': [
        Item(SQUARE_SHELF, 'wall', 1, 3, required=True),
        Item(BOOKSHELF, 'wall', chance=0.5),
    ],
    'corridor': [],  # kept clear for flying
}
