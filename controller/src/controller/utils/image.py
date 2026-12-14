from typing import Any

import numpy as np

type NumpyImage = np.ndarray[
    Any,
    np.dtype[np.integer[Any] | np.floating[Any]]
]
