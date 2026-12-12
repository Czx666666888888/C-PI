"""Fit independent contours in parallel, merging in the original detection order."""
import multiprocessing
from concurrent.futures import ProcessPoolExecutor

import cv2
import numpy as np

from vision.localization import Localization, contour_jobs, fit_contour


def _initialize(buffer):
    global _pixels
    cv2.setNumThreads(1)
    _pixels = np.frombuffer(buffer, dtype=np.uint8)


def _fit(job):
    height, width = job[3]
    return fit_contour(job, _pixels[:height * width].reshape(height, width))


class BlockWorkers:
    def __init__(self, count):
        context = multiprocessing.get_context('spawn')
        buffer = context.RawArray('B', 640 * 480)
        self.pixels = np.frombuffer(buffer, dtype=np.uint8)
        self.pool = ProcessPoolExecutor(count, mp_context=context,
                                        initializer=_initialize, initargs=(buffer,))

        # Start imports before accepting the first block frame.
        futures = [self.pool.submit(cv2.getNumThreads) for _ in range(count)]
        for future in futures:
            future.result()

    def fit(self, jobs, gray):
        # One camera producer. Finish every job before reusing this frame's pixels.
        self.pixels[:gray.size] = gray.ravel()
        return list(self.pool.map(_fit, jobs))

    def close(self):
        self.pool.shutdown(wait=True, cancel_futures=True)


class ParallelLocalization(Localization):
    def __init__(self, shape, workers, **kwargs):
        super().__init__(shape, **kwargs)
        self.workers = workers
        self.jobs = []

    def update(self, mask, color, origin, gray):
        self.gray = gray
        self.jobs.extend(contour_jobs(mask, color, origin, self.center))

    def draw(self, image, **kwargs):
        if self.jobs:
            for result in self.workers.fit(self.jobs, self.gray):
                if result is not None:
                    kind, area, target = result
                    self.candidates[kind].append((area, target))
            self.jobs.clear()
        super().draw(image, **kwargs)
