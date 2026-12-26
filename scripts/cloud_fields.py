"""按 PointCloud2 原始字节序和行跨度读取标量字段，不修改消息缓冲区。"""
import numpy as np
from sensor_msgs_py.point_cloud2 import dtype_from_fields


def cloud_fields(msg, names):
    if msg.row_step < msg.width * msg.point_step or len(msg.data) != msg.height * msg.row_step:
        raise ValueError("PointCloud2 行跨度或数据长度错误")
    dtype = dtype_from_fields(msg.fields, point_step=msg.point_step)
    if not set(names).issubset(dtype.names):
        raise ValueError(f"缺少标量字段 {set(names).difference(dtype.names)}")
    dtype = dtype.newbyteorder(">" if msg.is_bigendian else "<")
    records = np.ndarray((msg.height, msg.width), dtype=dtype, buffer=msg.data,
                         strides=(msg.row_step, msg.point_step))
    return {name: records[name].ravel() for name in names}


def cloud_xyz(msg):
    fields = cloud_fields(msg, "xyz")
    return np.column_stack([fields[name] for name in "xyz"]).astype(np.float64, copy=False)
