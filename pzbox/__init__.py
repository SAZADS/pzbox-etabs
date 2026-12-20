"""PZ Box: explicit panel-zone boxes for steel frames in ETABS.

The tool replaces each selected beam-column joint, which ETABS models as one
point, with a box of stiff members the size of the joint: column depth wide and
beam depth tall. Beams connect to the column faces and columns connect to the
top and bottom of the box, as in the Krawinkler panel-zone model that is common
in OpenSees.
"""

__version__ = "1.0.1"
