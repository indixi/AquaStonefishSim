"""Field-wise task/result encoding from 方案设计.pdf, pages 8-9.

Identifiers use zero-based sorted shared-table indexes; quantities use their
direct unsigned value. Singleton indexes still occupy one bit. These layout
choices must match at both peers. This module has no ROS or transport dependency.
"""


def _integer(value, low, high, name):
    if type(value) is not int or not low <= value <= high:
        raise ValueError("%s must be an integer in %d..%d" % (name, low, high))
    return value


def _fields(value, keys, name):
    if not isinstance(value, dict) or set(value) != set(keys):
        raise ValueError("invalid " + name + " fields")


def _ids(scene, name):
    if not isinstance(scene, dict) or not isinstance(scene.get(name), list) or not scene[name]:
        raise ValueError("missing shared " + name + " table")
    ids = []
    for item in scene[name]:
        if not isinstance(item, dict) or type(item.get("id")) is not int or item["id"] < 1:
            raise ValueError("invalid " + name + " identifier")
        ids.append(item["id"])
    if len(set(ids)) != len(ids):
        raise ValueError("duplicate " + name + " identifier")
    return tuple(sorted(ids))


class _Reader:
    def __init__(self, bits):
        if not isinstance(bits, str) or set(bits) - {"0", "1"}:
            raise ValueError("expected a binary bit string")
        self.bits = bits
        self.offset = 0

    def read(self, width):
        end = self.offset + width
        if end > len(self.bits):
            raise ValueError("truncated paper message")
        value = int(self.bits[self.offset:end], 2)
        self.offset = end
        return value

    def finish(self):
        if self.offset != len(self.bits):
            raise ValueError("trailing bits in paper message")


class PaperCodec:
    def __init__(self, scene, target_classes=1, max_rounds=31, max_visits=None, max_results=None):
        self.region_ids = _ids(scene, "regions")
        self.rendezvous_ids = _ids(scene, "rendezvous")
        self.target_classes = _integer(target_classes, 1, 65535, "target_classes")
        self.max_rounds = _integer(max_rounds, 1, 31, "max_rounds")
        count = len(self.region_ids)
        self.max_visits = _integer(count if max_visits is None else max_visits, 1, count, "max_visits")
        self.max_results = _integer(count if max_results is None else max_results, 1, count, "max_results")
        self.layout = {
            "robot_id": 2,
            "total_rounds": max(1, self.max_rounds.bit_length()),
            "target_class": max(1, (target_classes - 1).bit_length()),
            "rendezvous_id": max(1, (len(self.rendezvous_ids) - 1).bit_length()),
            "visit_count": max(1, self.max_visits.bit_length()),
            "region_id": max(1, (count - 1).bit_length()),
            "mode": 2,
            "result_count": max(1, self.max_results.bit_length()),
        }

    def _write(self, field, value):
        return format(value, "0%db" % self.layout[field])

    @staticmethod
    def _index(value, table, name):
        if type(value) is not int or value not in table:
            raise ValueError("unknown " + name)
        return table.index(value)

    def _read_id(self, reader, field, table):
        index = reader.read(self.layout[field])
        if index >= len(table):
            raise ValueError("unassigned " + field + " index")
        return table[index]

    def encode_visits(self, visits):
        if not isinstance(visits, list) or len(visits) > self.max_visits:
            raise ValueError("invalid visit count")
        encoded = []
        seen = set()
        for visit in visits:
            _fields(visit, ("region_id", "mode"), "visit")
            index = self._index(visit["region_id"], self.region_ids, "region_id")
            mode = _integer(visit["mode"], 1, 4, "mode")
            if visit["region_id"] in seen:
                raise ValueError("duplicate region visit")
            seen.add(visit["region_id"])
            encoded.append(self._write("region_id", index) + self._write("mode", mode - 1))
        return "".join(encoded)

    def _read_visits(self, reader, count):
        _integer(count, 0, self.max_visits, "visit_count")
        visits = [dict(region_id=self._read_id(reader, "region_id", self.region_ids),
                       mode=reader.read(self.layout["mode"]) + 1) for _ in range(count)]
        self.encode_visits(visits)  # Reject repeated region IDs as on the transmit side.
        return visits

    def decode_visits(self, bits, count):
        reader = _Reader(bits)
        visits = self._read_visits(reader, count)
        reader.finish()
        return visits

    def encode_plan(self, plan):
        _fields(plan, ("robot_id", "target_class", "rounds"), "plan")
        robot = _integer(plan["robot_id"], 1, 3, "robot_id")
        target = _integer(plan["target_class"], 1, self.target_classes, "target_class")
        rounds = plan["rounds"]
        if not isinstance(rounds, list):
            raise ValueError("rounds must be a list")
        _integer(len(rounds), 1, self.max_rounds, "total_rounds")
        encoded = [self._write("robot_id", robot - 1), self._write("total_rounds", len(rounds)),
                   self._write("target_class", target - 1)]
        for row in rounds:
            _fields(row, ("rendezvous_id", "visits"), "round")
            dock = self._index(row["rendezvous_id"], self.rendezvous_ids, "rendezvous_id")
            visits = self.encode_visits(row["visits"])
            encoded.extend((self._write("rendezvous_id", dock),
                            self._write("visit_count", len(row["visits"])), visits))
        return "".join(encoded)

    def decode_plan(self, bits):
        reader = _Reader(bits)
        robot = reader.read(self.layout["robot_id"]) + 1
        count = reader.read(self.layout["total_rounds"])
        target = reader.read(self.layout["target_class"]) + 1
        _integer(robot, 1, 3, "robot_id")
        _integer(count, 1, self.max_rounds, "total_rounds")
        _integer(target, 1, self.target_classes, "target_class")
        rounds = []
        for _ in range(count):
            dock = self._read_id(reader, "rendezvous_id", self.rendezvous_ids)
            visits = self._read_visits(reader, reader.read(self.layout["visit_count"]))
            rounds.append(dict(rendezvous_id=dock, visits=visits))
        reader.finish()
        return dict(robot_id=robot, target_class=target, rounds=rounds)

    def encode_result(self, region_ids):
        if not isinstance(region_ids, (list, tuple, set, frozenset)):
            raise ValueError("results must contain region identifiers")
        for region in region_ids:
            self._index(region, self.region_ids, "result region_id")
        regions = sorted(set(region_ids))
        if len(regions) > self.max_results:
            raise ValueError("too many detected regions")
        if not regions:
            return "0"
        return ("1" + self._write("result_count", len(regions)) +
                "".join(self._write("region_id", self.region_ids.index(region)) for region in regions))

    def decode_result(self, bits):
        reader = _Reader(bits)
        if reader.read(1) == 0:
            reader.finish()
            return []
        count = reader.read(self.layout["result_count"])
        _integer(count, 1, self.max_results, "result_count")
        regions = [self._read_id(reader, "region_id", self.region_ids) for _ in range(count)]
        reader.finish()
        if regions != sorted(set(regions)):
            raise ValueError("result regions must be sorted and unique")
        return regions
