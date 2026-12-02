// box2d.js facade: appended into the Emscripten factory by --post-js, after embind has put the
// bindings on Module. It wraps every one of them, so that:
//
// * a refused call throws a normal Error after the call has returned. src/bindings.cpp throws
//   nothing through Wasm frames: it records a code (State) that is read here.
// * the Wasm stack is where it was after any error, so errors a caller catches leak nothing.
// * a trap (a failed Box2D assertion, memory exhaustion, a stack overflow) retires the instance:
//   every later call throws. A trapped instance is never used again; make a new one.
//
// `Module.host` is for the embedding page or runtime, not for sandboxed code: limits, counts and
// whether the instance is still usable.
{
	// Indexed by bindings.cpp's BindingError.
	const MESSAGES = [
		'',
		'ids length must be a multiple of 3 (index1, world0, generation)',
		'the values array is shorter than the ids need',
		'the out array is shorter than the call needs',
		'counts, vertices and radii do not agree',
		'the world id is not valid (null, destroyed, or of another instance)',
		'the body id is not valid (null or destroyed)',
		'the shape id is not valid (null or destroyed)',
		'the joint id is not valid (null or destroyed)',
		'the chain id is not valid (null or destroyed)',
		'the contact id is not valid (the contact has ended)',
		'the dynamic tree is not valid (null or destroyed)',
		'the tree holds no proxy with that id',
		'the shape is of another type',
		'the joint is of another type',
		'a joint joins two bodies of the world it is created in',
		'an argument has a wrong type or value',
		'the limit on worlds is reached',
		'the limit on bodies is reached',
		'the limit on shapes is reached',
		'the limit on joints is reached',
		'the limit on dynamic trees is reached',
		'the limit on tree proxies is reached',
		'Box2D holds no more worlds',
		'',
		'',
		'',
	];
	const E_BOX2D = 24;
	const E_ASSERT = 25;
	const E_MEMORY = 26;
	const KINDS = [ 'worlds', 'bodies', 'shapes', 'joints', 'trees', 'treeProxies' ];

	const state = _b2js_state();
	const setLimits = _b2js_set_limits;
	const limitOf = _b2js_limit;
	const countOf = _b2js_count;
	for ( const name of [ '_b2js_state', '_b2js_set_limits', '_b2js_limit', '_b2js_count' ] ) delete Module[ name ];

	// The text bindings.cpp left in State.message. Read byte by byte: TextDecoder refuses a
	// resizable buffer in some browsers.
	const message = () =>
	{
		let text = '';
		for ( let at = state + 8, code; ( code = HEAPU8[ at ] ) !== 0 && at < state + 8 + 512; at++ ) text += String.fromCharCode( code );
		return text.trim();
	};

	// Why this instance can no longer be used, once it trapped.
	let retired = null;

	const refusal = ( name, code ) =>
	{
		HEAP32[ state >> 2 ] = 0;
		const text = code === E_BOX2D ? `Box2D refused it: ${message().replace( /^invalid input: /, '' )}` : MESSAGES[ code ];
		const error = code >= 1 && code <= 4 ? new RangeError( `box2d.js: ${name}: ${text}` ) : new Error( `box2d.js: ${name}: ${text}` );
		return error;
	};

	const retire = ( name, error ) =>
	{
		let code = 0;
		let text = '';
		try
		{
			code = HEAP32[ state >> 2 ];
			text = message();
		}
		catch
		{
			// The memory itself may be gone.
		}
		const why = code === E_ASSERT ? `a Box2D assertion failed: ${text}`
			: code === E_MEMORY ? 'it ran out of memory'
				: String( error && error.message || error );
		retired = `${name} stopped it (${why})`;
		return new Error( `box2d.js: ${name}: ${why}. This instance can no longer be used; create a new one.` );
	};

	// Errors that leave Wasm frames behind in an unknown state: a trap, or the JS stack running
	// out inside the module.
	const isFatal = ( error ) =>
		error instanceof WebAssembly.RuntimeError || error instanceof RangeError
		|| ( typeof InternalError === 'function' && error instanceof InternalError );

	const guard = ( name, raw, prepare ) => function ()
	{
		if ( retired !== null ) throw new Error( `box2d.js: ${name}: this instance can no longer be used: ${retired}. Create a new one.` );
		const args = prepare === undefined ? arguments : prepare.apply( null, arguments );
		const stack = stackSave();
		let result;
		try
		{
			result = raw.apply( null, args );
		}
		catch ( error )
		{
			if ( isFatal( error ) ) throw retire( name, error );
			// embind refused an argument before the call: nothing ran, but be sure of the stack.
			stackRestore( stack );
			HEAP32[ state >> 2 ] = 0;
			throw error;
		}
		const code = HEAP32[ state >> 2 ];
		if ( code !== 0 ) throw refusal( name, code );
		return result;
	};

	// bindings.cpp converts each of a chain's materials with embind, which throws on a value that
	// is not a whole b2SurfaceMaterial. So it gets plain copies that are: no caller's getter runs
	// under Wasm frames, and nothing throws there.
	const isMaterial = ( value ) => typeof value.friction === 'number' && typeof value.restitution === 'number'
		&& typeof value.rollingResistance === 'number' && typeof value.tangentSpeed === 'number'
		&& typeof value.userMaterialId === 'bigint' && typeof value.customColor === 'number';
	const PREPARE = {
		b2CreateChain( bodyId, def )
		{
			const refuse = () => new TypeError( 'box2d.js: b2CreateChain: def.materials must be a list of whole b2SurfaceMaterial values' );
			if ( typeof def !== 'object' || def === null || !Array.isArray( def.materials ) ) throw refuse();
			// One material a segment at most: no need to copy more than the shapes there may be.
			if ( def.materials.length > limitOf( 2 ) ) throw new Error( `box2d.js: b2CreateChain: ${MESSAGES[ 19 ]}` );
			const materials = Array.from( def.materials, ( value ) =>
			{
				if ( typeof value !== 'object' || value === null ) throw refuse();
				const { friction, restitution, rollingResistance, tangentSpeed, userMaterialId, customColor } = value;
				const material = { friction, restitution, rollingResistance, tangentSpeed, userMaterialId, customColor };
				if ( !isMaterial( material ) ) throw refuse();
				return material;
			} );
			return [ bodyId, { ...def, materials } ];
		},
	};

	for ( const name of Object.keys( Module ) )
	{
		const value = Module[ name ];
		if ( typeof value === 'function' && /^(?:b2|nilo_)/.test( name ) ) Module[ name ] = guard( name, value, PREPARE[ name ] );
	}

	const whole = ( value, name ) =>
	{
		if ( !Number.isInteger( value ) || value < 0 || value > 0x7fffffff ) throw new RangeError( `box2d.js: limits.${name} must be a whole number from 0 to 2^31 - 1` );
		return value;
	};
	const read = ( of ) => Object.fromEntries( KINDS.map( ( kind, index ) => [ kind, of( index ) ] ) );

	Module.host = Object.freeze( {
		/** Why the instance can no longer be used (it trapped), or null. */
		get retired() { return retired; },
		/** What the instance may hold at once. A limit left out keeps its value. */
		setLimits( limits )
		{
			if ( retired !== null ) return;
			const next = { ...read( limitOf ), ...limits };
			setLimits( ...KINDS.map( ( kind ) => whole( next[ kind ], kind ) ) );
		},
		limits: () => ( retired === null ? read( limitOf ) : read( () => 0 ) ),
		/** What the instance holds now. */
		counts: () => ( retired === null ? read( countOf ) : read( () => 0 ) ),
		/** The size of the instance's memory, which grows and never shrinks. */
		memoryBytes: () => HEAPU8.length,
		/** Box2D log lines dropped so far (those that were not a refused input, which throw). */
		droppedLogs: () => ( retired === null ? HEAP32[ ( state >> 2 ) + 1 ] : 0 ),
	} );
}
