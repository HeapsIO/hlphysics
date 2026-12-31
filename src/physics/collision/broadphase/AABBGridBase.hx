package physics.collision.broadphase;

class AABBGridBase {
	public static inline var BLOCK_BITS = 5;
	public static inline var BLOCK_SIZE = 1 << BLOCK_BITS;
	public static inline var BLOCK_CELLS = BLOCK_SIZE * BLOCK_SIZE;
	static inline var MAX_BODY_CELLS = 16384.;
	static inline var MAX_BLOCKS = 1 << 20;

	public static var defaultCellSize = 4.;

	var leaves : StaticArray<TreeNode>;
	var allocated : Int;
	var freeSlot : Int;
	var leafCount : Int;
	var aabbInflate : Scalar;
	var cellSize : Float;
	var invCell : Float;
	var header : Int;
	var blocks : hl.NativeArray<AABBGridBlock>;
	var blocksX : Int;
	var blocksY : Int;
	var blocksW : Int;
	var blocksH : Int;
	var farBlocks : Map<Int, AABBGridBlock>;
	var bigSlots : Array<Int>;
	@:packed var bounds : AABB;
	@:packed var nextBox : AABB;
	public var grid2d(default, null) : Grid2d;

	function new( aabbInflate : Scalar, initSize : Int, header : Int ) {
		this.aabbInflate = aabbInflate;
		this.header = header;
		cellSize = defaultCellSize;
		invCell = 1 / cellSize;
		init(initSize);
	}

	function init( initSize : Int ) {
		allocated = Math.imax(16, initSize >> 1);
		leaves = new StaticArray(TreeNode, allocated);
		for( i in 0...allocated ) {
			var n = leaves.pushEmpty();
			n.nextID = i + 1 < allocated ? i + 1 : TreeNode.NULL_TREE_NODE;
			n.height = -1;
		}
		freeSlot = 0;
		leafCount = 0;
		blocks = null;
		blocksX = blocksY = blocksW = blocksH = 0;
		farBlocks = null;
		bigSlots = [];
		bounds.min.set(1e30, 1e30, 1e30);
		bounds.max.set(-1e30, -1e30, -1e30);
		grid2d?.clear();
	}

	public inline function addBody( aabb : AABB, id : BodyID ) : Int {
		var s = allocSlot();
		var n = leaves.get(s);
		n.bodyID = id;
		n.rightChild = TreeNode.NULL_TREE_NODE;
		storeBox(n, aabb);
		grid2d?.add(n.aabb);
		insertSlot(s);
		return s;
	}

	public function addBodies( aabbs : Array<AABB>, ids : Array<BodyID>, outNodes : Array<Int> ) {
		outNodes.resize(aabbs.length);
		for( i in 0...aabbs.length )
			outNodes[i] = addBody(aabbs[i], ids[i]);
	}

	public function removeBody( nodeID : Int ) {
		Assert.t(nodeID >= 0 && nodeID < allocated);
		var n = leaves.get(nodeID);
		Assert.t(n.isLeaf());
		grid2d?.remove(n.aabb);
		removeSlot(nodeID);
		n.height = -1;
		n.nextID = freeSlot;
		freeSlot = nodeID;
		leafCount--;
	}

	public inline function updateBody( nodeID : Int, aabb : AABB, forceReinsert : Bool ) : Bool {
		Assert.t(nodeID >= 0 && nodeID < allocated);
		var n = leaves.get(nodeID);
		Assert.t(n.isLeaf());
		var moved = forceReinsert || !n.aabb.containsAABB(aabb);
		if( moved ) {
			grid2d?.remove(n.aabb);
			if( isBig(n) ) {
				removeSlot(nodeID);
				storeBox(n, aabb);
				insertSlot(nodeID);
			} else
				moveSlot(nodeID, n, aabb);
			grid2d?.add(n.aabb);
		}
		return moved;
	}

	public inline function getTreeNode( nodeID : Int ) : TreeNode {
		return leaves.get(nodeID);
	}

	public function enableGrid2d( cellSize : Float ) {
		grid2d = new Grid2d(cellSize);
		for( i in 0...allocated ) {
			var n = leaves.get(i);
			if( n.isLeaf() )
				grid2d.add(n.aabb);
		}
	}

	public function reset( initSize : Int = 16 ) {
		init(initSize);
	}

	#if heaps
	public function makeDebugObj() : h3d.scene.Object {
		var root = new h3d.scene.Object();
		for( i in 0...allocated ) {
			var n = leaves.get(i);
			if( !n.isLeaf() )
				continue;
			var b = new h3d.col.Bounds();
			b.xMin = n.aabb.min.x;
			b.yMin = n.aabb.min.y;
			b.zMin = n.aabb.min.z;
			b.xMax = n.aabb.max.x;
			b.yMax = n.aabb.max.y;
			b.zMax = n.aabb.max.z;
			root.addChild(new h3d.scene.Box(0xFF00FF00, b, true));
		}
		return root;
	}
	#end

	inline function beginQuery( visitor : TreeVisitor ) : BroadphaseQuery {
		if( visitor.inUse )
			throw "Can't use already in-use Visitor!";
		visitor.inUse = true;
		var q = visitor.query;
		if( q == null ) {
			q = new BroadphaseQuery();
			visitor.query = q;
		}
		return q;
	}

	inline function visitBig<T : TreeVisitor>( visitor : T, scan : AABBGridScan ) : Bool {
		var go = true;
		for( s in bigSlots ) {
			var n = leaves.get(s);
			if( scan.overlaps(n) && !visitor.visitBody(n) ) {
				go = false;
				break;
			}
		}
		return go;
	}

	inline function visitAll<T : TreeVisitor>( visitor : T ) {
		#if !release
		warnFullScan(visitor);
		#end
		for( i in 0...allocated ) {
			var n = leaves.get(i);
			if( n.isLeaf() && !visitor.visitBody(n) )
				break;
		}
	}

	inline function visitRange<T : TreeVisitor>( visitor : T, scan : AABBGridScan, mark : Int, b : AABBGridBlock, from : Int, to : Int, zmax : Float, sorted : Bool ) : Bool {
		var marks = visitor.marks, pool = b.pool, zp = b.zpool;
		var go = true;
		var k = from;
		while( k < to ) {
			if( sorted && zp[k] > zmax )
				break;
			var s = pool[k++];
			if( marks[s] == mark )
				continue;
			marks[s] = mark;
			var n = leaves.get(s);
			if( scan.overlaps(n) && !visitor.visitBody(n) ) {
				go = false;
				break;
			}
		}
		return go;
	}

	inline function beginMarks( visitor : TreeVisitor ) : Int {
		var m = visitor.marks;
		if( m == null || m.length < allocated ) {
			m = new hl.NativeArray<Int>(allocated);
			visitor.marks = m;
			visitor.mark = 0;
		}
		var mark = ++visitor.mark;
		if( mark == 0x7FFFFFFF ) {
			for( i in 0...m.length ) m[i] = 0;
			mark = visitor.mark = 1;
		}
		return mark;
	}

	function newBlock() : AABBGridBlock {
		return new AABBGridBlock(header, false);
	}

	function insertCells( s : Int, box : AABB ) {
		iterCells(box, (cx, cy) -> cellInsert(cx, cy, s));
	}

	function removeCells( s : Int, box : AABB ) {
		iterCells(box, (cx, cy) -> cellRemove(cx, cy, s));
	}

	function moveInCells( s : Int, n : TreeNode, next : AABB ) : Bool {
		return true;
	}

	function allocSlot() : Int {
		if( freeSlot == TreeNode.NULL_TREE_NODE ) {
			var old = allocated;
			allocated *= 2;
			leaves.resize(allocated);
			for( i in old...allocated ) {
				var n = leaves.pushEmpty();
				n.nextID = i + 1 < allocated ? i + 1 : TreeNode.NULL_TREE_NODE;
				n.height = -1;
			}
			freeSlot = old;
		}
		var s = freeSlot;
		var n = leaves.get(s);
		freeSlot = n.nextID;
		n.nextID = TreeNode.NULL_TREE_NODE;
		n.height = 0;
		leafCount++;
		return s;
	}

	function insertSlot( s : Int ) {
		var n = leaves.get(s);
		var fx0 = std.Math.ffloor(n.aabb.min.x * invCell), fx1 = std.Math.ffloor(n.aabb.max.x * invCell);
		var fy0 = std.Math.ffloor(n.aabb.min.y * invCell), fy1 = std.Math.ffloor(n.aabb.max.y * invCell);
		var tooBig = (fx1 - fx0 + 1) * (fy1 - fy0 + 1) > MAX_BODY_CELLS;
		n.leftChild = tooBig ? 1 : 0;
		if( tooBig )
			bigSlots.push(s);
		else
			insertCells(s, n.aabb);
	}

	function removeSlot( s : Int ) {
		var n = leaves.get(s);
		if( isBig(n) )
			bigSlots.remove(s);
		else
			removeCells(s, n.aabb);
	}

	function moveSlot( s : Int, n : TreeNode, aabb : AABB ) {
		var box = n.aabb, next = nextBox;
		inflate(next, aabb);
		var sameCells = cell(next.min.x) == cell(box.min.x) && cell(next.max.x) == cell(box.max.x) && cell(next.min.y) == cell(box.min.y) && cell(next.max.y) == cell(box.max.y);
		if( sameCells && moveInCells(s, n, next) ) {
			box.load(next);
			expandBounds(box);
			return;
		}
		removeCells(s, box);
		box.load(next);
		expandBounds(box);
		insertSlot(s);
	}

	function setBlock( bx : Int, by : Int, b : AABBGridBlock ) {
		if( b != null && !inBlocks(bx, by) )
			growBlocks(bx, by);
		if( inBlocks(bx, by) )
			blocks[(bx - blocksX) + (by - blocksY) * blocksW] = b;
		else if( b != null ) {
			if( farBlocks == null ) farBlocks = new Map();
			farBlocks.set(farKey(bx, by), b);
		} else
			farBlocks?.remove(farKey(bx, by));
	}

	function growBlocks( bx : Int, by : Int ) {
		var x0 = blocksX, x1 = blocksX + blocksW, y0 = blocksY, y1 = blocksY + blocksH;
		if( blocksW == 0 ) {
			x0 = bx - 4;
			x1 = bx + 5;
			y0 = by - 4;
			y1 = by + 5;
		} else {
			if( bx < x0 ) x0 = bx - (blocksW >> 1);
			if( bx >= x1 ) x1 = bx + 1 + (blocksW >> 1);
			if( by < y0 ) y0 = by - (blocksH >> 1);
			if( by >= y1 ) y1 = by + 1 + (blocksH >> 1);
		}
		var w = x1 - x0, h = y1 - y0;
		if( w * h > MAX_BLOCKS )
			return;
		var nb = new hl.NativeArray<AABBGridBlock>(w * h);
		for( y in 0...blocksH )
			for( x in 0...blocksW )
				nb[(x + blocksX - x0) + (y + blocksY - y0) * w] = blocks[x + y * blocksW];
		blocks = nb;
		blocksX = x0;
		blocksY = y0;
		blocksW = w;
		blocksH = h;
		if( farBlocks != null )
			for( k in [for( k in farBlocks.keys() ) k] ) {
				var fx = (k << 16) >> 16, fy = k >> 16;
				if( inBlocks(fx, fy) ) {
					blocks[(fx - blocksX) + (fy - blocksY) * blocksW] = farBlocks.get(k);
					farBlocks.remove(k);
				}
			}
	}

	inline function cellInsert( cx : Int, cy : Int, s : Int ) {
		var b = ensureBlock(cx, cy);
		var at = b.append(cellPos(cx, cy));
		b.pool[at] = s;
	}

	inline function cellRemove( cx : Int, cy : Int, s : Int ) {
		var b = blockAt(cx, cy);
		Assert.t(b != null);
		if( b != null ) {
			var p = cellPos(cx, cy);
			var cells = b.cells, pool = b.pool;
			var i = cellStart(cells, p), last = i + cellLength(cells, p) - 1;
			while( i <= last && pool[i] != s )
				i++;
			Assert.t(i <= last);
			if( i <= last ) {
				pool[i] = pool[last];
				releaseItem(b, p, cx, cy);
			}
		}
	}

	inline function iterCells( box : AABB, fct : Int -> Int -> Void ) {
		for( cy in cell(box.min.y)...cell(box.max.y) + 1 )
			for( cx in cell(box.min.x)...cell(box.max.x) + 1 )
				fct(cx, cy);
	}

	inline function ensureBlock( cx : Int, cy : Int ) : AABBGridBlock {
		var b = blockAt(cx, cy);
		if( b == null ) {
			b = newBlock();
			setBlock(cx >> BLOCK_BITS, cy >> BLOCK_BITS, b);
		}
		return b;
	}

	inline function releaseItem( b : AABBGridBlock, p : Int, cx : Int, cy : Int ) {
		if( b.shrink(p) )
			setBlock(cx >> BLOCK_BITS, cy >> BLOCK_BITS, null);
	}

	inline function storeBox( n : TreeNode, aabb : AABB ) {
		inflate(n.aabb, aabb);
		expandBounds(n.aabb);
	}

	inline function inflate( dst : AABB, aabb : AABB ) {
		if( aabbInflate == 0 )
			dst.load(aabb);
		else {
			var k : Float = aabbInflate * 0.5;
			var gx = (aabb.max.x - aabb.min.x) * k, gy = (aabb.max.y - aabb.min.y) * k, gz = (aabb.max.z - aabb.min.z) * k;
			dst.min.set(aabb.min.x - gx, aabb.min.y - gy, aabb.min.z - gz);
			dst.max.set(aabb.max.x + gx, aabb.max.y + gy, aabb.max.z + gz);
		}
	}

	inline function expandBounds( box : AABB ) {
		if( box.min.x < bounds.min.x ) bounds.min.x = box.min.x;
		if( box.min.y < bounds.min.y ) bounds.min.y = box.min.y;
		if( box.min.z < bounds.min.z ) bounds.min.z = box.min.z;
		if( box.max.x > bounds.max.x ) bounds.max.x = box.max.x;
		if( box.max.y > bounds.max.y ) bounds.max.y = box.max.y;
		if( box.max.z > bounds.max.z ) bounds.max.z = box.max.z;
	}

	inline function cell( v : Float ) : Int {
		return std.Math.floor(v * invCell);
	}

	inline function isBig( n : TreeNode ) : Bool {
		return n.leftChild != 0;
	}

	inline function blockAt( cx : Int, cy : Int ) : AABBGridBlock {
		var bx = cx >> BLOCK_BITS, by = cy >> BLOCK_BITS;
		return inBlocks(bx, by) ? blocks[(bx - blocksX) + (by - blocksY) * blocksW] : farBlocks == null ? null : farBlocks.get(farKey(bx, by));
	}

	inline function inBlocks( bx : Int, by : Int ) : Bool {
		return bx >= blocksX && by >= blocksY && bx < blocksX + blocksW && by < blocksY + blocksH;
	}

	inline function farKey( bx : Int, by : Int ) : Int {
		return (bx & 0xFFFF) | (by << 16);
	}

	inline function cellPos( cx : Int, cy : Int ) : Int {
		return ((cx & (BLOCK_SIZE - 1)) | ((cy & (BLOCK_SIZE - 1)) << BLOCK_BITS)) * header;
	}

	inline function cellStart( cells : hl.BytesAccess<Int>, p : Int ) : Int {
		return cells[p + AABBGridBlock.OFF];
	}

	inline function cellLength( cells : hl.BytesAccess<Int>, p : Int ) : Int {
		return cells[p + AABBGridBlock.LEN];
	}

	#if !release
	static var warned = new haxe.ds.ObjectMap<Dynamic, Bool>();
	static function warnFullScan( v : TreeVisitor ) {
		var cl : Dynamic = Type.getClass(v);
		if( warned.exists(cl) )
			return;
		warned.set(cl, true);
		trace(Type.getClassName(cl) + " does not override TreeVisitor.getQuery: every body is visited");
	}
	#end
}

class AABBGridBlock {
	public static inline var OFF = 0;
	public static inline var LEN = 1;
	public static inline var CAP = 2;

	public var cells : hl.BytesAccess<Int>;
	public var pool : hl.BytesAccess<Int>;
	public var zpool : hl.BytesAccess<Scalar>;
	public var poolSize = 0;
	public var poolCap = 64;
	public var items = 0;
	public var used = 0;
	var header : Int;

	public function new( header : Int, sorted : Bool ) {
		this.header = header;
		var size = (AABBGridBase.BLOCK_CELLS * header) << 2;
		var bytes = new hl.Bytes(size);
		bytes.fill(0, size, 0);
		cells = bytes;
		pool = new hl.Bytes(poolCap << 2);
		if( sorted ) zpool = new hl.Bytes(poolCap << zpool.sizeBits);
	}

	public inline function append( p : Int ) : Int {
		var len = cells[p + LEN];
		if( len == cells[p + CAP] ) grow(p, len);
		if( len == 0 ) used++;
		items++;
		cells[p + LEN] = len + 1;
		return cells[p + OFF] + len;
	}

	public inline function shrink( p : Int ) : Bool {
		var len = cells[p + LEN] - 1;
		cells[p + LEN] = len;
		items--;
		var empty = false;
		if( len == 0 ) {
			(cells : hl.Bytes).fill(p << 2, header << 2, 0);
			empty = --used == 0;
		}
		if( !empty && poolSize > 1024 && poolSize > items * 3 )
			compact();
		return empty;
	}

	public inline function moveItems( to : Int, from : Int, len : Int ) {
		pool.blit(to, pool, from, len);
		if( zpool != null ) zpool.blit(to, zpool, from, len);
	}

	function grow( p : Int, len : Int ) {
		var cap = cells[p + CAP];
		var ncap = cap == 0 ? 4 : cap * 2;
		reserve(poolSize + ncap);
		var off = poolSize;
		if( len > 0 ) moveItems(off, cells[p + OFF], len);
		poolSize += ncap;
		cells[p + OFF] = off;
		cells[p + CAP] = ncap;
	}

	function reserve( need : Int ) {
		if( need <= poolCap )
			return;
		var nc = poolCap;
		while( need > nc ) nc *= 2;
		var np : hl.BytesAccess<Int> = new hl.Bytes(nc << 2);
		np.blit(0, pool, 0, poolSize);
		pool = np;
		if( zpool != null ) {
			var nz : hl.BytesAccess<Scalar> = new hl.Bytes(nc << zpool.sizeBits);
			nz.blit(0, zpool, 0, poolSize);
			zpool = nz;
		}
		poolCap = nc;
	}

	function compact() {
		var nc = Math.imax(64, ((items * 5) >> 1) + 4);
		var np : hl.BytesAccess<Int> = new hl.Bytes(nc << 2);
		var nz : hl.BytesAccess<Scalar> = null;
		if( zpool != null ) nz = new hl.Bytes(nc << zpool.sizeBits);
		var size = 0;
		for( i in 0...AABBGridBase.BLOCK_CELLS ) {
			var p = i * header;
			var len = cells[p + LEN];
			if( len == 0 )
				continue;
			np.blit(size, pool, cells[p + OFF], len);
			if( nz != null ) nz.blit(size, zpool, cells[p + OFF], len);
			cells[p + OFF] = size;
			cells[p + CAP] = len + (len >> 1) + 1;
			size += cells[p + CAP];
		}
		pool = np;
		zpool = nz;
		poolCap = nc;
		poolSize = size;
	}
}

@:access(physics.collision.broadphase.AABBGridBase)
class AABBGridScan {
	static inline var EPS = 0.01;

	public var minX : Scalar;
	public var minY : Scalar;
	public var minZ : Scalar;
	public var maxX : Scalar;
	public var maxY : Scalar;
	public var maxZ : Scalar;
	public var tmin : Float;
	public var tmax : Float;
	public var cx0 : Int;
	public var cx1 : Int;
	public var cy0 : Int;
	public var cy1 : Int;

	public inline function new() {
		minX = minY = minZ = maxX = maxY = maxZ = tmin = tmax = 0.;
		cx0 = cx1 = cy0 = cy1 = 0;
	}

	public inline function begin( g : AABBGridBase, q : BroadphaseQuery ) : Bool {
		var ok = true;
		var gb = g.bounds;
		if( !q.isRay ) {
			var box = q.box;
			minX = box.min.x - EPS;
			minY = box.min.y - EPS;
			minZ = box.min.z - EPS;
			maxX = box.max.x + EPS;
			maxY = box.max.y + EPS;
			maxZ = box.max.z + EPS;
			var x0 : Float = minX > gb.min.x ? minX : gb.min.x, x1 : Float = maxX < gb.max.x ? maxX : gb.max.x;
			var y0 : Float = minY > gb.min.y ? minY : gb.min.y, y1 : Float = maxY < gb.max.y ? maxY : gb.max.y;
			if( x0 > x1 || y0 > y1 )
				ok = false;
			else {
				cx0 = g.cell(x0);
				cx1 = g.cell(x1);
				cy0 = g.cell(y0);
				cy1 = g.cell(y1);
			}
		} else {
			var o = q.origin, d = q.dir;
			var hx : Float = q.halfExtent.x + EPS, hy : Float = q.halfExtent.y + EPS, hz : Float = q.halfExtent.z + EPS;
			var t0 = 0., t1 : Float = q.maxFraction;
			if( d.x == 0 ) {
				if( o.x < gb.min.x - hx || o.x > gb.max.x + hx )
					ok = false;
			} else {
				var lo = (gb.min.x - hx - o.x) / d.x, hi = (gb.max.x + hx - o.x) / d.x;
				if( lo > hi ) { var t = lo; lo = hi; hi = t; }
				if( lo > t0 ) t0 = lo;
				if( hi < t1 ) t1 = hi;
			}
			if( d.y == 0 ) {
				if( o.y < gb.min.y - hy || o.y > gb.max.y + hy )
					ok = false;
			} else {
				var lo = (gb.min.y - hy - o.y) / d.y, hi = (gb.max.y + hy - o.y) / d.y;
				if( lo > hi ) { var t = lo; lo = hi; hi = t; }
				if( lo > t0 ) t0 = lo;
				if( hi < t1 ) t1 = hi;
			}
			if( t0 > t1 )
				ok = false;
			if( ok ) {
				tmin = t0;
				tmax = t1;
				var xa = o.x + d.x * t0, xb = o.x + d.x * t1;
				var ya = o.y + d.y * t0, yb = o.y + d.y * t1;
				var za = o.z + d.z * t0, zb = za;
				if( d.z != 0 )
					zb = t1 < 1e30 ? o.z + d.z * t1 : d.z > 0 ? 1e30 : -1e30;
				minX = (xa < xb ? xa : xb) - hx;
				maxX = (xa < xb ? xb : xa) + hx;
				minY = (ya < yb ? ya : yb) - hy;
				maxY = (ya < yb ? yb : ya) + hy;
				minZ = (za < zb ? za : zb) - hz;
				maxZ = (za < zb ? zb : za) + hz;
				cy0 = g.cell(minY);
				cy1 = g.cell(maxY);
			}
		}
		return ok;
	}

	public inline function row( g : AABBGridBase, q : BroadphaseQuery, cy : Int ) : Bool {
		var ok = true;
		if( q.isRay ) {
			var o = q.origin, d = q.dir;
			var hx : Float = q.halfExtent.x + EPS, hy : Float = q.halfExtent.y + EPS;
			var ta = tmin, tb = tmax;
			if( d.y != 0 ) {
				var lo = (cy * g.cellSize - hy - o.y) / d.y, hi = ((cy + 1) * g.cellSize + hy - o.y) / d.y;
				if( lo > hi ) { var t = lo; lo = hi; hi = t; }
				if( lo > ta ) ta = lo;
				if( hi < tb ) tb = hi;
			}
			if( ta > tb )
				ok = false;
			else {
				var xa = o.x + d.x * ta, xb = o.x + d.x * tb;
				cx0 = g.cell((xa < xb ? xa : xb) - hx);
				cx1 = g.cell((xa < xb ? xb : xa) + hx);
			}
		}
		return ok;
	}

	public inline function overlaps( n : TreeNode ) : Bool {
		var b = n.aabb;
		return b.max.x >= minX && b.min.x <= maxX && b.max.y >= minY && b.min.y <= maxY && b.max.z >= minZ && b.min.z <= maxZ;
	}
}
