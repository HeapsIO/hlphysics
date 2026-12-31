package physics.collision.broadphase;

private class Grid2dBlock {
	public var cells : hl.Bytes;
	public var used = 0;
	public function new() {
		cells = new hl.Bytes(Grid2d.BLOCK_CELLS * 12);
		cells.fill(0, Grid2d.BLOCK_CELLS * 12, 0);
	}
}

class Grid2d {
	public static inline var BLOCK_BITS = 6;
	public static inline var BLOCK_SIZE = 1 << BLOCK_BITS;
	public static inline var BLOCK_CELLS = BLOCK_SIZE * BLOCK_SIZE;

	var invCell : Float;
	var blocks = new Map<Int, Grid2dBlock>();
	var hasLast = false;
	var lastKey = 0;
	var lastBlock : Grid2dBlock;

	public function new( cellSize : Float ) {
		invCell = 1 / cellSize;
	}

	public function clear() {
		blocks = new Map();
		hasLast = false;
		lastBlock = null;
	}

	inline function blockKey( cx : Int, cy : Int ) {
		return ((cx >> BLOCK_BITS) & 0xFFFF) | ((cy >> BLOCK_BITS) << 16);
	}

	inline function cellPos( cx : Int, cy : Int ) {
		return ((cx & (BLOCK_SIZE - 1)) | ((cy & (BLOCK_SIZE - 1)) << BLOCK_BITS)) * 12;
	}

	inline function getBlock( key : Int ) {
		if( !hasLast || key != lastKey ) {
			lastBlock = blocks.get(key);
			lastKey = key;
			hasLast = true;
		}
		return lastBlock;
	}

	public function add( aabb : AABB ) {
		var minZ : Single = aabb.min.z, maxZ : Single = aabb.max.z;
		for( cy in std.Math.floor(aabb.min.y * invCell)...std.Math.floor(aabb.max.y * invCell) + 1 )
			for( cx in std.Math.floor(aabb.min.x * invCell)...std.Math.floor(aabb.max.x * invCell) + 1 ) {
				var key = blockKey(cx, cy);
				var b = getBlock(key);
				if( b == null ) {
					b = new Grid2dBlock();
					blocks.set(key, b);
					lastBlock = b;
				}
				var p = cellPos(cx, cy);
				var n = b.cells.getI32(p);
				if( n == 0 ) {
					b.used++;
					b.cells.setF32(p + 4, minZ);
					b.cells.setF32(p + 8, maxZ);
				} else {
					if( minZ < b.cells.getF32(p + 4) ) b.cells.setF32(p + 4, minZ);
					if( maxZ > b.cells.getF32(p + 8) ) b.cells.setF32(p + 8, maxZ);
				}
				b.cells.setI32(p, n + 1);
			}
	}

	public function remove( aabb : AABB ) {
		for( cy in std.Math.floor(aabb.min.y * invCell)...std.Math.floor(aabb.max.y * invCell) + 1 )
			for( cx in std.Math.floor(aabb.min.x * invCell)...std.Math.floor(aabb.max.x * invCell) + 1 ) {
				var key = blockKey(cx, cy);
				var b = getBlock(key);
				Assert.t(b != null);
				var p = cellPos(cx, cy);
				var n = b.cells.getI32(p) - 1;
				Assert.t(n >= 0);
				b.cells.setI32(p, n);
				if( n == 0 && --b.used == 0 ) {
					blocks.remove(key);
					lastBlock = null;
				}
			}
	}

	public function mayOverlap( minX : Float, minY : Float, minZ : Float, maxX : Float, maxY : Float, maxZ : Float ) {
		for( cy in std.Math.floor(minY * invCell)...std.Math.floor(maxY * invCell) + 1 )
			for( cx in std.Math.floor(minX * invCell)...std.Math.floor(maxX * invCell) + 1 ) {
				var b = getBlock(blockKey(cx, cy));
				if( b == null )
					continue;
				var p = cellPos(cx, cy);
				if( b.cells.getI32(p) > 0 && b.cells.getF32(p + 4) <= maxZ && b.cells.getF32(p + 8) >= minZ )
					return true;
			}
		return false;
	}
}
