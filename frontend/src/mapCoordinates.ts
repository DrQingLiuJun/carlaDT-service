import type {Coords} from './types';

export function mapCoordinates(frame?: Coords) {
    return {
        toX: (x: number) => frame ? (x - frame.x_offset) / frame.x_scale : x,
        toY: (y: number) => frame
            ? frame.y_anchor_mocap + (y - frame.y_anchor_map) / (frame.y_sign * frame.y_scale)
            : y,
        fromX: (x: number) => frame ? frame.x_offset + x * frame.x_scale : x,
        fromY: (y: number) => frame
            ? frame.y_anchor_map + (y - frame.y_anchor_mocap) * frame.y_sign * frame.y_scale
            : y,
    };
}
