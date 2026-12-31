package physics.collision.broadphase;

import physics.collision.broadphase.Broadphase.IBroadphase;
import physics.collision.broadphase.AABBGridBase.AABBGridBlock;
import physics.collision.broadphase.AABBGridBase.AABBGridScan;

class AABBGrid2DZ extends AABBGridBase implements IBroadphase {
	static inline var TALL_START = AABBGridBlock.CAP + 1;
	static inline var SMALL_START = AABBGridBlock.CAP + 2;

	static inline var HUGE = 0;
	static inline var TALL = 1;
	static inline var SMALL = 2;

	public static var tallHeight = 8.;
	public static var hugeHeight = 64.;

	var tallZ : Float;
	var hugeZ : Float;

	public function new( aabbInflate : Scalar, initSize : Int = 16 ) {
		super(aabbInflate, initSize, SMALL_START + 1);
		tallZ = tallHeight;
		hugeZ = hugeHeight;
	}

	@:generic
	public function walkTree<T : TreeVisitor>( visitor : T ) : Void {
		if( leafCount == 0 )
			return;
		var q = beginQuery(visitor);
		var scan = new AABBGridScan();
		if( !visitor.getQuery(q) )
			visitAll(visitor);
		else if( scan.begin(this, q) && visitBig(visitor, scan) ) {
			var mark = beginMarks(visitor);
			var zlo = scan.minZ, zhi = scan.maxZ;
			var go = true;
			var cy = scan.cy0;
			while( go && cy <= scan.cy1 ) {
				if( scan.row(this, q, cy) ) {
					var cx = scan.cx0;
					while( go && cx <= scan.cx1 ) {
						var b = blockAt(cx, cy);
						if( b != null ) {
							var p = cellPos(cx, cy), cells = b.cells;
							var off = cellStart(cells, p), tallAt = off + tallStart(cells, p), smallAt = off + smallStart(cells, p), end = off + cellLength(cells, p);
							go = visitRange(visitor, scan, mark, b, off, tallAt, 1e30, false)
								&& visitRange(visitor, scan, mark, b, lowerBound(b.zpool, tallAt, smallAt, zlo - hugeZ), smallAt, zhi, true)
								&& visitRange(visitor, scan, mark, b, lowerBound(b.zpool, smallAt, end, zlo - tallZ), end, zhi, true);
						}
						cx++;
					}
				}
				cy++;
			}
		}
		visitor.inUse = false;
	}

	override function newBlock() : AABBGridBlock {
		return new AABBGridBlock(header, true);
	}

	override function insertCells( s : Int, box : AABB ) {
		var z : Float = box.min.z, cls = classOf(box);
		iterCells(box, (cx, cy) -> sortedInsert(cx, cy, s, z, cls));
	}

	override function removeCells( s : Int, box : AABB ) {
		var z : Float = box.min.z, cls = classOf(box);
		iterCells(box, (cx, cy) -> sortedRemove(cx, cy, s, z, cls));
	}

	override function moveInCells( s : Int, n : TreeNode, next : AABB ) : Bool {
		var box = n.aabb;
		var cls = classOf(box);
		var same = classOf(next) == cls;
		var z : Float = box.min.z, nz : Float = next.min.z;
		if( same && nz != z )
			iterCells(box, (cx, cy) -> sortedMove(cx, cy, s, z, nz, cls));
		return same;
	}

	function sortedInsert( cx : Int, cy : Int, s : Int, z : Float, cls : Int ) {
		var b = ensureBlock(cx, cy);
		var p = cellPos(cx, cy);
		var end = b.append(p);
		var cells = b.cells;
		var off = cellStart(cells, p), tallAt = off + tallStart(cells, p), smallAt = off + smallStart(cells, p);
		var at;
		if( cls == HUGE ) {
			at = tallAt;
			cells[p + TALL_START] = tallAt - off + 1;
			cells[p + SMALL_START] = smallAt - off + 1;
		} else if( cls == TALL ) {
			at = lowerBound(b.zpool, tallAt, smallAt, z);
			cells[p + SMALL_START] = smallAt - off + 1;
		} else
			at = lowerBound(b.zpool, smallAt, end, z);
		if( at < end )
			b.moveItems(at + 1, at, end - at);
		b.pool[at] = s;
		b.zpool[at] = z;
	}

	function sortedRemove( cx : Int, cy : Int, s : Int, z : Float, cls : Int ) {
		var b = blockAt(cx, cy);
		Assert.t(b != null);
		if( b == null )
			return;
		var p = cellPos(cx, cy);
		var i = findSorted(b, p, s, z, cls);
		Assert.t(i >= 0);
		if( i < 0 )
			return;
		var cells = b.cells;
		var off = cellStart(cells, p), last = off + cellLength(cells, p) - 1;
		if( i < last )
			b.moveItems(i, i + 1, last - i);
		var rel = i - off;
		if( rel < tallStart(cells, p) ) cells[p + TALL_START] = tallStart(cells, p) - 1;
		if( rel < smallStart(cells, p) ) cells[p + SMALL_START] = smallStart(cells, p) - 1;
		releaseItem(b, p, cx, cy);
	}

	function sortedMove( cx : Int, cy : Int, s : Int, z : Float, nz : Float, cls : Int ) {
		var b = blockAt(cx, cy);
		if( b == null )
			return;
		var p = cellPos(cx, cy);
		var k = findSorted(b, p, s, z, cls);
		if( k < 0 )
			return;
		var pool = b.pool, zp = b.zpool;
		if( cls == HUGE ) {
			zp[k] = nz;
			return;
		}
		var cells = b.cells;
		var off = cellStart(cells, p);
		var from = off + (cls == TALL ? tallStart(cells, p) : smallStart(cells, p));
		var to = off + (cls == TALL ? smallStart(cells, p) : cellLength(cells, p));
		while( k > from && zp[k - 1] > nz ) {
			pool[k] = pool[k - 1];
			zp[k] = zp[k - 1];
			k--;
		}
		while( k < to - 1 && zp[k + 1] < nz ) {
			pool[k] = pool[k + 1];
			zp[k] = zp[k + 1];
			k++;
		}
		pool[k] = s;
		zp[k] = nz;
	}

	inline function findSorted( b : AABBGridBlock, p : Int, s : Int, z : Float, cls : Int ) : Int {
		var cells = b.cells;
		var off = cellStart(cells, p);
		var tallAt = off + tallStart(cells, p), smallAt = off + smallStart(cells, p);
		var from = off, to = tallAt;
		if( cls == TALL ) {
			from = lowerBound(b.zpool, tallAt, smallAt, z);
			to = smallAt;
		} else if( cls == SMALL ) {
			to = off + cellLength(cells, p);
			from = lowerBound(b.zpool, smallAt, to, z);
		}
		var r = -1;
		var pool = b.pool;
		for( i in from...to )
			if( pool[i] == s ) {
				r = i;
				break;
			}
		return r;
	}

	inline function classOf( box : AABB ) : Int {
		var ext : Float = box.max.z - box.min.z;
		return ext > hugeZ ? HUGE : ext > tallZ ? TALL : SMALL;
	}

	inline function tallStart( cells : hl.BytesAccess<Int>, p : Int ) : Int {
		return cells[p + TALL_START];
	}

	inline function smallStart( cells : hl.BytesAccess<Int>, p : Int ) : Int {
		return cells[p + SMALL_START];
	}

	inline function lowerBound( zp : hl.BytesAccess<Scalar>, lo : Int, hi : Int, z : Float ) : Int {
		while( lo < hi ) {
			var m = (lo + hi) >> 1;
			if( zp[m] < z ) lo = m + 1 else hi = m;
		}
		return lo;
	}
}
