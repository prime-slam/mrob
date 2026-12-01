import mrob.pybind.geometry 
from mrob.pybind.geometry import *

import mrob.pybind.registration
from mrob.pybind.registration import *

from mrob.pybind import *

# Add version informaiton

try:
    from importlib.metadata import version
except ImportError:
    # Python < 3.8
    from importlib_metadata import version

try:
    __version__ = version("mrob")
except Exception:
    __version__ = "unknown"