"""Confirm text and average positions over consecutive processed frames."""


class PositionAverager:
    def __init__(self, frames=3, tolerance=35):
        if frames < 1 or tolerance < 0:
            raise ValueError('invalid position stability settings')
        self.frames = frames
        self.tolerance = tolerance
        self.reset()

    def reset(self):
        self.tracks = []

    def update(self, detections):
        """Accept (label, x, y) in display order. Match each prior track at most once."""
        if self.frames == 1:
            return list(detections)
        matches = []
        for current_index, (label, x, y) in enumerate(detections):
            for track_index, track in enumerate(self.tracks):
                previous_label, px, py = track[-1]
                if label != previous_label:
                    continue
                history = track[-(self.frames - 1):]
                if any(max(abs(x - hx), abs(y - hy)) > self.tolerance for _, hx, hy in history):
                    continue
                matches.append(((x-px)**2 + (y-py)**2, current_index, track_index))

        next_tracks = [[detection] for detection in detections]
        assigned = set()
        used = set()
        for _, current_index, track_index in sorted(matches):
            if current_index in assigned or track_index in used:
                continue
            assigned.add(current_index)
            used.add(track_index)
            next_tracks[current_index] = self.tracks[track_index][-(self.frames - 1):] + next_tracks[current_index]
        self.tracks = next_tracks
        return [(track[-1][0], sum(v[1] for v in track) / self.frames,
                 sum(v[2] for v in track) / self.frames)
                for track in self.tracks if len(track) == self.frames]


class StableValue:
    def __init__(self, frames=3, tolerance=35):
        if frames < 1 or tolerance < 0:
            raise ValueError('invalid stability settings')
        self.frames = frames
        self.positions = PositionAverager(frames, tolerance)
        self.reset()

    def reset(self):
        self.previous = None
        self.count = 0
        self.positions.reset()

    def update(self, value):
        if value is None or (isinstance(value, tuple) and not value[1]):
            self.reset()
            return None
        if isinstance(value, tuple):
            color, valid, x, y = value
            stable = self.positions.update([(color, x, y)])
            if not stable:
                return None
            _, avg_x, avg_y = stable[0]
            return color, valid, round(avg_x), round(avg_y)
        same = value == self.previous
        self.count = self.count + 1 if same else 1
        self.previous = value
        return value if self.count >= self.frames else None
