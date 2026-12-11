"""
BluePilot Backend Video Module
Video processing, streaming, and export functionality
"""

# metadata before export/remux: those load the routes package, whose scanner imports get_video_files back from here
from .ffmpeg import FFmpegProcess, stream_ffmpeg_logs
from .metadata import (
    get_video_duration_from_cache,
    get_video_duration,
    get_video_files,
    get_log_files,
)
from .export import (
    route_export_key,
    get_export_output_path,
    generate_route_export_filename,
    export_is_up_to_date,
    format_route_export_status,
    broadcast_route_export_update,
    generate_route_export,
    stream_route_export,
)
from .remux import (
    remux_segment_to_cache,
    prefetch_next_segments,
)

__all__ = [
    'FFmpegProcess',
    'broadcast_route_export_update',
    'export_is_up_to_date',
    'format_route_export_status',
    'generate_route_export',
    'generate_route_export_filename',
    'get_export_output_path',
    'get_log_files',
    'get_video_duration',
    'get_video_duration_from_cache',
    'get_video_files',
    'prefetch_next_segments',
    'remux_segment_to_cache',
    'route_export_key',
    'stream_ffmpeg_logs',
    'stream_route_export',
]
