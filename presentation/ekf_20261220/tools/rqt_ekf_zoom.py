"""Usage: python3 rqt_ekf_zoom.py OUT_DIR
rqt_graph-style zoom on ekf_filter_node, drawn with docs/01_development/06_ros_stack/images/ros_graph/draw_graph.py
from the same graph.json (vehicle 2 demo stack, ros/real-car f5e7f7c)."""
import os, sys
G = os.path.join(os.path.dirname(os.path.abspath(__file__)), '../../../docs/01_development/06_ros_stack/images/ros_graph')
src = open(os.path.join(G, 'draw_graph.py')).read(); src = src[:src.index("draw('00_overview'")]
sys.argv = ['draw_graph.py', os.path.join(G, 'graph.json'), sys.argv[1]]
exec(compile(src, 'draw_graph.py', 'exec'))
draw('11_rqt_graph_ekf', ['/ekf_filter_node'], 'rqt_graph zoom: ekf_filter_node (vehicle 2 demo stack, live 2026-12-20)\\nbold = EKF, grey = nodes on the other side of its topics')
