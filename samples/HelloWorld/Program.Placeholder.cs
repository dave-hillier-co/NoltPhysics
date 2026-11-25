// The program's entry point is translated with the last level of the port. Until then this keeps the project
// buildable; the symbol is defined in Port.Symbols.props once type registration is ported.
#if !NOLT_APPS
internal static class PlaceholderProgram
{
	private static void Main()
	{
	}
}
#endif
