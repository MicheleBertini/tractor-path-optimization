from shapely.geometry import box


class Field:
    def __init__(self, width, height, entrance):
        self.width = width
        self.height = height
        self.entrance = entrance
        self.geometry = box(0, 0, width, height)

    def area(self):
        return self.width * self.height

    def perimeter(self):
        return 2 * (self.width + self.height)
