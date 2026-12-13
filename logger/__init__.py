"""Murmur leader-node UART logger package.

Split out of the monolithic BX_test_logger.py.  Each module owns one concern:

    parser.py       LeaderMatrixParser + MatrixSnapshot
    mds.py          classical MDS + reflection-continuity normalization
    csv_writer.py   distance-matrix CSV append, MDS-positions CSV atomic write
    sink.py         thread-safe stdout + log-file sink
"""
